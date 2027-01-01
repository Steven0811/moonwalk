"""Host side of firmware/bus_bridge: framed USB protocol + Feetech STS packet helpers.

Frame: A5 5A CMD LEN PAYLOAD CHK, CHK = ~(CMD + LEN + sum(PAYLOAD)) & 0xFF; replies use CMD | 0x80.
Servo values: 16-bit little-endian, BIT15 = sign (sign-magnitude).
"""

from __future__ import annotations

import socket
import struct
import time

try:
    import serial
except ImportError:          # UDP only (e.g. Windows' own Python without pyserial)
    serial = None

CMD_RAW, CMD_CYCLE, CMD_PING, CMD_INFO = 0x01, 0x02, 0x03, 0x04
CMD_I2C_WRITE, CMD_I2C_READ, CMD_TICK = 0x05, 0x06, 0x07
FLAG_WRITE, FLAG_READ, FLAG_SYNC_READ = 1, 2, 4

INST_PING, INST_READ, INST_WRITE = 0x01, 0x02, 0x03


def enc_sm(v: int) -> int:
    return (0x8000 | (-v & 0x7FFF)) if v < 0 else (v & 0x7FFF)


def dec_sm(v: int) -> int:
    return -(v & 0x7FFF) if v & 0x8000 else v


def servo_packet(sid: int, inst: int, params: bytes = b"") -> bytes:
    length = len(params) + 2
    body = bytes([sid, length, inst]) + params
    return b"\xff\xff" + body + bytes([~sum(body) & 0xFF])


class BridgeError(RuntimeError):
    pass


class Bridge:
    def __init__(self, port: str = "/dev/ttyACM0", timeout: float = 0.2):
        self.ser = serial.Serial(port, 115200, timeout=timeout)
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def close(self) -> None:
        self.ser.close()

    # --- framing ---
    def _send(self, cmd: int, payload: bytes) -> None:
        if len(payload) > 255:
            raise ValueError("payload too long")
        body = bytes([cmd, len(payload)]) + payload
        self.ser.write(b"\xa5\x5a" + body + bytes([~sum(body) & 0xFF]))

    def _recv(self) -> tuple[int, bytes]:
        while True:
            b = self.ser.read(1)
            if not b:
                raise BridgeError("timeout waiting for frame")
            if b == b"\xa5":
                if self.ser.read(1) == b"\x5a":
                    break
        hdr = self.ser.read(2)
        if len(hdr) < 2:
            raise BridgeError("short header")
        cmd, n = hdr
        rest = self.ser.read(n + 1)
        if len(rest) < n + 1:
            raise BridgeError("short frame")
        payload, chk = rest[:n], rest[n]
        if (~(cmd + n + sum(payload)) & 0xFF) != chk:
            raise BridgeError("bad checksum")
        if cmd == 0xFF:
            raise BridgeError(f"bridge error code {payload[0] if payload else '?'}")
        return cmd, payload

    def request(self, cmd: int, payload: bytes = b"") -> bytes:
        # The protocol has no sequence number. If one reply arrives after its
        # request timed out (measured 2026-12-19: a USB stall under usbipd), every
        # later request would get the previous one's reply. Drop stale bytes
        # before sending, and skip replies to other commands.
        self.desyncs = getattr(self, "desyncs", 0)
        if self.ser.in_waiting:
            self.ser.reset_input_buffer()
            self.desyncs += 1
        self._send(cmd, payload)
        for _ in range(4):
            rcmd, p = self._recv()
            if rcmd == (cmd | 0x80):
                return p
            self.desyncs += 1
        raise BridgeError(f"unexpected reply 0x{rcmd:02X} to 0x{cmd:02X}")

    # --- commands ---
    def ping(self, payload: bytes = b"") -> bytes:
        return self.request(CMD_PING, payload)

    def info(self) -> dict:
        p = self.request(CMD_INFO)
        d = {"bus_echo": bool(p[0]), "baud": struct.unpack_from("<I", p, 1)[0]}
        if len(p) >= 15:     # Wi-Fi build
            d.update(net_up=bool(p[5]), mode="station" if p[6] else "ap", ip=".".join(str(b) for b in p[7:11]),
                     rssi=struct.unpack_from("<b", p, 11)[0], channel=p[12], udp_port=struct.unpack_from("<H", p, 13)[0])
        return d

    def raw(self, packet: bytes, expect: int, timeout_ms: int = 5) -> tuple[bool, int, bytes]:
        p = self.request(CMD_RAW, bytes([expect, timeout_ms]) + packet)
        return p[0] == 0, struct.unpack_from("<I", p, 1)[0], p[5:]

    def i2c_write(self, addr: int, reg: int, data: bytes) -> bool:
        """I2C0 (GP20/GP21) write of data to reg; True if acknowledged."""
        return self.request(CMD_I2C_WRITE, bytes([addr, reg]) + bytes(data))[0] == 0

    def i2c_read(self, addr: int, reg: int, n: int) -> bytes | None:
        p = self.request(CMD_I2C_READ, bytes([addr, reg, n]))
        return p[1 : 1 + n] if p[0] == 0 else None

    @staticmethod
    def tick_payload(write_pkt: bytes, read_pkt: bytes, read_expect: int, read_timeout_ms: int,
                     i2c: tuple[int, int, int] | None) -> bytes:
        ia, ir, n_i2c = i2c if i2c else (0, 0, 0)
        return (bytes([len(write_pkt)]) + write_pkt + bytes([read_expect, read_timeout_ms, len(read_pkt)])
                + read_pkt + bytes([ia, ir, n_i2c]))

    @staticmethod
    def tick_parse(p: bytes) -> tuple[bool, bytes, bytes | None]:
        got = p[1]
        rx = p[2:2 + got]
        k = 2 + got
        ist, n = p[k], p[k + 1]
        return p[0] == 0, rx, (p[k + 2:k + 2 + n] if ist == 0 and n else None)

    def tick(self, write_pkt: bytes, read_pkt: bytes, read_expect: int, read_timeout_ms: int,
             i2c: tuple[int, int, int] | None) -> tuple[bool, bytes, bytes | None]:
        """One control-loop exchange (bus_bridge TICK): write packet, read packet, I2C read, in one round trip.
        Returns (read ok, read bytes, i2c data or None)."""
        p = self.request(CMD_TICK, self.tick_payload(write_pkt, read_pkt, read_expect, read_timeout_ms, i2c))
        got = p[1]
        rx = p[2:2 + got]
        k = 2 + got
        ist, n = p[k], p[k + 1]
        return p[0] == 0, rx, (p[k + 2:k + 2 + n] if ist == 0 and n else None)

    def read_reg(self, sid: int, addr: int, n: int) -> bytes | None:
        """Single READ; returns the n data bytes or None."""
        ok, _, rx = self.raw(servo_packet(sid, INST_READ, bytes([addr, n])), expect=6 + n)
        if not ok or len(rx) < 6 + n or rx[2] != sid:
            return None
        return rx[5 : 5 + n]

    def cycle(self, ids: list[int], goals: list[int] | None = None, read: bool = True,
              sync_read: bool = False) -> dict:
        flags = (FLAG_WRITE if goals is not None else 0) | (FLAG_READ if read else 0)
        flags |= FLAG_SYNC_READ if sync_read else 0
        payload = bytes([flags, len(ids)]) + bytes(ids)
        if goals is not None:
            payload += b"".join(struct.pack("<H", enc_sm(g)) for g in goals)
        p = self.request(CMD_CYCLE, payload)
        t_write, t_read, n_ok = struct.unpack_from("<IIB", p, 0)
        pos, spd, ok = [], [], []
        for i in range(len(ids)):
            o, rp, rs = struct.unpack_from("<BHH", p, 9 + 5 * i)
            ok.append(bool(o))
            pos.append(dec_sm(rp) if o else None)
            spd.append(dec_sm(rs) if o else None)
        return {"t_write_us": t_write, "t_read_us": t_read, "n_ok": n_ok, "ok": ok, "pos": pos, "speed": spd}


class UdpBridge(Bridge):
    """The same protocol over Wi-Fi (bus_bridge env mango_x4_wifi): one frame per UDP datagram, prefixed by a
    2-byte little-endian sequence number that the reply repeats. A lost request or reply is resent (every
    command is idempotent: goal writes, register writes, reads); stale replies are dropped by sequence number.
    Counters: sent, resent, lost (gave up), stale."""

    def __init__(self, host: str, port: int = 5006, timeout: float = 0.03, tries: int = 3):
        self.addr = (host, port)
        self.timeout, self.tries = timeout, tries
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout)
        self.seq = 0
        self.stats = {"sent": 0, "resent": 0, "lost": 0, "stale": 0}
        self.desyncs = 0

    def close(self) -> None:
        self.sock.close()

    @staticmethod
    def _frame(cmd: int, payload: bytes) -> bytes:
        body = bytes([cmd, len(payload)]) + payload
        return b"\xa5\x5a" + body + bytes([~sum(body) & 0xFF])

    # --- pipelined use (one request in flight while the host does other work) ---
    def send_nowait(self, cmd: int, payload: bytes = b"") -> int:
        self.seq = (self.seq + 1) & 0xFFFF
        self._pending = (self.seq, cmd, struct.pack("<H", self.seq) + self._frame(cmd, payload))
        self.sock.sendto(self._pending[2], self.addr)
        self.stats["sent"] += 1
        return self.seq

    def recv_pending(self, wait: float) -> bytes | None:
        """Reply to the last send_nowait, waiting at most `wait` s; None if it did not come (counted as lost)."""
        seq, cmd, _ = self._pending
        t_end = time.perf_counter() + wait
        while True:
            left = t_end - time.perf_counter()
            self.sock.settimeout(max(left, 0.0005))
            try:
                data, _ = self.sock.recvfrom(1024)
            except (socket.timeout, BlockingIOError):
                if left <= 0:
                    self.stats["lost"] += 1
                    self.stats["pipe_lost"] = self.stats.get("pipe_lost", 0) + 1
                    return None
                continue
            if len(data) < 7 or struct.unpack_from("<H", data)[0] != seq:
                self.stats["stale"] += 1
                continue
            return self._check(data[2:], cmd)

    def _check(self, f: bytes, cmd: int) -> bytes:
        rcmd, n = f[2], f[3]
        if f[0] != 0xA5 or f[1] != 0x5A or len(f) != n + 5 or (~(rcmd + n + sum(f[4:4 + n])) & 0xFF) != f[-1]:
            raise BridgeError("bad UDP frame")
        if rcmd == 0xFF:
            raise BridgeError(f"bridge error code {f[4] if n else '?'}")
        if rcmd != (cmd | 0x80):
            raise BridgeError(f"unexpected reply 0x{rcmd:02X} to 0x{cmd:02X}")
        return f[4:4 + n]

    def request(self, cmd: int, payload: bytes = b"") -> bytes:
        if len(payload) > 255:
            raise ValueError("payload too long")
        self.seq = (self.seq + 1) & 0xFFFF
        dgram = struct.pack("<H", self.seq) + self._frame(cmd, payload)
        for attempt in range(self.tries):
            self.sock.sendto(dgram, self.addr)
            self.stats["sent"] += 1
            if attempt:
                self.stats["resent"] += 1
            t_end = time.perf_counter() + self.timeout
            while True:
                left = t_end - time.perf_counter()
                if left <= 0:
                    break
                self.sock.settimeout(left)
                try:
                    data, _ = self.sock.recvfrom(1024)
                except socket.timeout:
                    break
                if len(data) < 7 or struct.unpack_from("<H", data)[0] != self.seq:
                    self.stats["stale"] += 1
                    continue
                return self._check(data[2:], cmd)
        self.stats["lost"] += 1
        raise BridgeError(f"no UDP reply from {self.addr[0]}:{self.addr[1]} after {self.tries} tries")


def open_bridge(port: str) -> Bridge:
    """'/dev/ttyACM0' (USB) or 'udp:<host>[:<port>]' (Wi-Fi build)."""
    if port.startswith("udp:"):
        host, _, p = port[4:].partition(":")
        return UdpBridge(host or "192.168.4.1", int(p) if p else 5006)
    return Bridge(port)
