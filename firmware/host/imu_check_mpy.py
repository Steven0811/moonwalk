"""Check the BMI270 IMU through the board's MicroPython REPL (board flashed with MicroPython, not bus_bridge).

Uploads the Bosch config file (firmware/vendor/bosch_bmi270/bmi270_config.bin) over I2C0 GP20/GP21, checks
INTERNAL_STATUS, then samples accelerometer + gyroscope at 100 Hz and prints mean / standard deviation.
Writes only to the IMU's registers and nothing to the board's filesystem (the config is held in RAM).

    python3 imu_check_mpy.py [--port /dev/ttyACM0] [--seconds 1]
"""

from __future__ import annotations

import argparse
import pathlib
import time

import serial

CFG = pathlib.Path(__file__).resolve().parents[1] / "vendor" / "bosch_bmi270" / "bmi270_config.bin"

SETUP = """
import time, struct
from machine import I2C, Pin
Pin(4, Pin.IN); Pin(5, Pin.IN)   # GP4/GP5 must not also be routed to I2C0
i2c = I2C(0, sda=Pin(20), scl=Pin(21), freq=400000)
A = 0x68
r = lambda reg, n=1: i2c.readfrom_mem(A, reg, n)
w = lambda reg, v: i2c.writeto_mem(A, reg, bytes([v]))
cfg = bytearray()
print('chip_id 0x%02x' % r(0)[0])
"""

INIT = """
w(0x7E, 0xB6); time.sleep_ms(5)          # soft reset
w(0x7C, 0x00); time.sleep_ms(2)          # PWR_CONF: advanced power save off
w(0x59, 0x00)                            # INIT_CTRL: start upload
for i in range(0, len(cfg), 32):
    w(0x5B, (i // 2) & 0x0F)
    w(0x5C, (i // 2) >> 4)
    i2c.writeto_mem(A, 0x5E, cfg[i:i + 32])
w(0x59, 0x01)                            # INIT_CTRL: upload done
time.sleep_ms(30)
st = r(0x21)[0]
print('cfg bytes %d  internal_status 0x%02x  (low nibble 1 = init ok)' % (len(cfg), st))
w(0x7D, 0x0E)                            # PWR_CTRL: acc + gyr + temp
w(0x40, 0xA8); w(0x41, 0x00)             # ACC 100 Hz normal, +-2 g
w(0x42, 0xA9); w(0x43, 0x00)             # GYR 200 Hz normal, +-2000 dps
w(0x7C, 0x02)                            # PWR_CONF: performance mode
time.sleep_ms(50)
print('err 0x%02x  status 0x%02x' % (r(0x02)[0], r(0x03)[0]))
"""

SAMPLE = """
n = int({n}); acc = [[0.0]*n for _ in range(3)]; gyr = [[0.0]*n for _ in range(3)]
t0 = time.ticks_ms()
for k in range(n):
    d = struct.unpack('<hhhhhh', r(0x0C, 12))
    for a in range(3):
        acc[a][k] = d[a] / 16384; gyr[a][k] = d[3 + a] / 16.4
    time.sleep_ms(10)
el = time.ticks_diff(time.ticks_ms(), t0)
def ms(v):
    m = sum(v) / len(v); return m, (sum((x - m) ** 2 for x in v) / len(v)) ** 0.5
for name, s, u in (('acc', acc, 'g'), ('gyr', gyr, 'dps')):
    parts = []
    for i, ax in enumerate('xyz'):
        m, sd = ms(s[i]); parts.append('%s %+.4f (sd %.4f)' % (ax, m, sd))
    print(name, ' '.join(parts), u)
mx, my, mz = (sum(v) / n for v in acc)
print('|acc| %.4f g   samples %d in %d ms   temp %.1f C' % ((mx*mx+my*my+mz*mz) ** 0.5, n, el, 23 + struct.unpack('<h', r(0x22, 2))[0] / 512))
"""


class RawRepl:
    def __init__(self, port: str):
        self.s = serial.Serial(port, 115200, timeout=0.1)
        self.s.write(b"\r\x03\x03")
        time.sleep(0.3)
        self.s.read(100000)
        self.s.write(b"\x01")
        time.sleep(0.3)
        if b"raw REPL" not in self.s.read(100000):
            raise RuntimeError("no raw REPL: is the board running MicroPython?")

    def exec(self, code: str, timeout: float = 20) -> str:
        self.s.write(code.encode() + b"\x04")
        buf, t = b"", time.time()
        while time.time() - t < timeout:
            buf += self.s.read(4096)
            if buf.count(b"\x04") >= 2 and buf.endswith(b">"):
                break
        out, _, rest = buf.partition(b"\x04")
        err = rest.partition(b"\x04")[0]
        if err.strip():
            raise RuntimeError(err.decode(errors="replace"))
        return out.decode(errors="replace").removeprefix("OK")

    def close(self) -> None:
        self.s.write(b"\x02")
        self.s.close()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--seconds", type=float, default=1.0)
    args = ap.parse_args()
    cfg = CFG.read_bytes()
    assert len(cfg) == 8192, len(cfg)
    repl = RawRepl(args.port)
    try:
        print(repl.exec(SETUP), end="")
        for i in range(0, len(cfg), 1024):  # hold the config in board RAM, 1 KB per exec
            repl.exec(f"cfg += bytes.fromhex('{cfg[i:i + 1024].hex()}')")
        print(repl.exec(INIT), end="")
        print(repl.exec(SAMPLE.format(n=round(args.seconds * 100)), timeout=args.seconds + 20), end="")
    finally:
        repl.close()


if __name__ == "__main__":
    main()
