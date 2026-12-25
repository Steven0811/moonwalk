"""Host side of firmware/bus_bridge: framed USB protocol + Feetech STS packet helpers.

Frame: A5 5A CMD LEN PAYLOAD CHK, CHK = ~(CMD + LEN + sum(PAYLOAD)) & 0xFF; replies use CMD | 0x80.
Servo values: 16-bit little-endian, BIT15 = sign (sign-magnitude).
"""

from __future__ import annotations

import struct
import time

import serial

CMD_RAW, CMD_CYCLE, CMD_PING, CMD_INFO = 0x01, 0x02, 0x03, 0x04
CMD_I2C_WRITE, CMD_I2C_READ = 0x05, 0x06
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
        return {"bus_echo": bool(p[0]), "baud": struct.unpack_from("<I", p, 1)[0]}

    def raw(self, packet: bytes, expect: int, timeout_ms: int = 5) -> tuple[bool, int, bytes]:
        p = self.request(CMD_RAW, bytes([expect, timeout_ms]) + packet)
        return p[0] == 0, struct.unpack_from("<I", p, 1)[0], p[5:]

    def i2c_write(self, addr: int, reg: int, data: bytes) -> bool:
        """I2C0 (GP20/GP21) write of data to reg; True if acknowledged."""
        return self.request(CMD_I2C_WRITE, bytes([addr, reg]) + bytes(data))[0] == 0

    def i2c_read(self, addr: int, reg: int, n: int) -> bytes | None:
        p = self.request(CMD_I2C_READ, bytes([addr, reg, n]))
        return p[1 : 1 + n] if p[0] == 0 else None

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
