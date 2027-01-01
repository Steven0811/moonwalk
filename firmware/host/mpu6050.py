"""MPU-6050 IMU driver (GY-521 module) on top of any I2C read/write functions; same interface as bmi270.BMI270.

    python3 mpu6050.py [--port /dev/ttyACM0] [--seconds 5]     # stand-alone check through firmware/bus_bridge

Set-up (InvenSense MPU-6000/6050 register map rev 4.2): reset, wake with the X-gyro PLL as clock, DLPF 44 Hz (acc) /
42 Hz (gyro), sample rate 1 kHz / (1 + 4) = 200 Hz, accelerometer +-2 g, gyroscope +-2000 dps (the BMI270 ranges).
Registers are big-endian. Many GY-521 boards carry clones: WHO_AM_I 0x68 (genuine 6050), 0x70 / 0x71 / 0x73 / 0x72 /
0x98 are accepted and reported (MPU-6500 / 9250 / 9255 / clones with the same register layout for these registers).

Axes are the chip's own (silkscreen) axes; the pelvis mapping comes from the IMU mount calibration (servo_ui pose check).
"""

from __future__ import annotations

import math
import struct
import time
from typing import Callable

ADDR = 0x68                      # AD0 low / open (GY-521 pulls AD0 low)
WHO_AM_I_OK = {0x68: "MPU-6050", 0x70: "MPU-6500 / clone", 0x71: "MPU-9250", 0x73: "MPU-9255", 0x72: "clone",
               0x98: "clone"}
ACC_LSB_PER_G = 16384.0          # +-2 g
GYR_LSB_PER_DPS = 16.4           # +-2000 dps


class MPU6050:
    def __init__(self, write: Callable[[int, int, bytes], bool], read: Callable[[int, int, int], bytes | None],
                 addr: int = ADDR):
        self.w, self.r, self.addr = write, read, addr
        self.ok = False
        self.info: dict = {}
        self.who = None

    def _w(self, reg: int, data) -> None:
        data = bytes([data]) if isinstance(data, int) else bytes(data)
        if not self.w(self.addr, reg, data):
            raise OSError(f"MPU-6050 write 0x{reg:02X} not acknowledged")

    def _r(self, reg: int, n: int = 1) -> bytes:
        b = self.r(self.addr, reg, n)
        if b is None:
            raise OSError(f"MPU-6050 read 0x{reg:02X} failed")
        return b

    def init(self) -> dict:
        t0 = time.perf_counter()
        who = self._r(0x75)[0]
        if who not in WHO_AM_I_OK:
            raise OSError(f"WHO_AM_I 0x{who:02X}: not an MPU-6050 family chip")
        self.who = who
        self._w(0x6B, 0x80)           # PWR_MGMT_1: device reset
        time.sleep(0.1)
        self._w(0x6B, 0x01)           # wake, clock = PLL with X gyro reference
        time.sleep(0.01)
        self._w(0x6C, 0x00)           # PWR_MGMT_2: all axes on
        self._w(0x1A, 0x03)           # CONFIG: DLPF 44 Hz acc / 42 Hz gyro (gyro output rate 1 kHz)
        self._w(0x19, 0x04)           # SMPLRT_DIV: 1 kHz / 5 = 200 Hz
        self._w(0x1B, 0x18)           # GYRO_CONFIG: +-2000 dps
        self._w(0x1C, 0x00)           # ACCEL_CONFIG: +-2 g
        if who != 0x68:               # MPU-6500 family: the accelerometer has its own DLPF (ACCEL_CONFIG2)
            self._w(0x1D, 0x03)       # A_DLPF_CFG 3: 44.8 Hz (on the 6050 CONFIG sets both)
        time.sleep(0.05)
        back = self._r(0x1A, 4)       # CONFIG, GYRO_CONFIG... read back: 0x1A, 0x1B, 0x1C (0x19 before)
        if back[0] & 0x07 != 0x03 or back[1] & 0x18 != 0x18 or back[2] & 0x18 != 0x00:
            raise OSError(f"config read-back {back[:3].hex()} (expected 03 18 00)")
        self.ok = True
        self.info = {"chip": WHO_AM_I_OK[who], "chip_id": f"0x{who:02X}", "init_s": round(time.perf_counter() - t0, 2)}
        return self.info

    BURST = (0x3B, 14)                # ACCEL_X..Z, TEMP, GYRO_X..Z (big-endian): the per-loop read

    def read(self) -> dict:
        return self.parse(self._r(*self.BURST))

    def parse(self, d: bytes) -> dict:
        ax, ay, az, t, gx, gy, gz = struct.unpack(">7h", d)
        self._t_raw = t
        acc = [ax / ACC_LSB_PER_G, ay / ACC_LSB_PER_G, az / ACC_LSB_PER_G]
        gyr = [gx / GYR_LSB_PER_DPS, gy / GYR_LSB_PER_DPS, gz / GYR_LSB_PER_DPS]
        n = math.sqrt(sum(a * a for a in acc)) or 1.0
        tilt_x = math.degrees(math.atan2(acc[1], acc[2]))
        tilt_y = math.degrees(math.atan2(-acc[0], math.hypot(acc[1], acc[2])))
        return {"acc_g": acc, "gyr_dps": gyr, "acc_norm_g": n, "tilt_x_deg": tilt_x, "tilt_y_deg": tilt_y}

    def read_temp(self) -> float:
        t = struct.unpack(">h", self._r(0x41, 2))[0]
        # MPU-6050: T = raw / 340 + 36.53; the 6500 family: raw / 333.87 + 21
        return t / 340.0 + 36.53 if self.who == 0x68 else t / 333.87 + 21.0


def main() -> None:
    import argparse
    import statistics
    from bridge import Bridge

    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--seconds", type=float, default=5.0)
    a = ap.parse_args()
    br = Bridge(a.port)
    try:
        found = [ad for ad in (0x68, 0x69) if br.i2c_read(ad, 0x75, 1) is not None]
        print("I2C devices answering WHO_AM_I at 0x68/0x69:", [f"0x{x:02X}" for x in found] or "none")
        imu = MPU6050(br.i2c_write, br.i2c_read, found[0] if found else ADDR)
        print("init:", imu.init())
        print("temperature: %.1f C" % imu.read_temp())
        rows, fails, t0 = [], 0, time.perf_counter()
        dts = []
        while time.perf_counter() - t0 < a.seconds:
            t1 = time.perf_counter()
            try:
                rows.append(imu.read())
            except OSError:
                fails += 1
            dts.append((time.perf_counter() - t1) * 1000)
            time.sleep(max(0.0, 0.01 - (time.perf_counter() - t1)))
        n = len(rows)
        print(f"{n} reads in {a.seconds:g} s, {fails} failed; read time mean {statistics.fmean(dts):.2f} ms, "
              f"max {max(dts):.2f} ms")
        for k, lab, unit in (("acc_g", "acc", "g"), ("gyr_dps", "gyro", "dps")):
            for i, ax in enumerate("xyz"):
                v = [r[k][i] for r in rows]
                print(f"  {lab} {ax}: mean {statistics.fmean(v):+.4f} {unit}, std {statistics.pstdev(v):.4f}")
        print("  |acc| mean %.4f g; tilt x %.2f deg, tilt y %.2f deg" % (
            statistics.fmean(r["acc_norm_g"] for r in rows), statistics.fmean(r["tilt_x_deg"] for r in rows),
            statistics.fmean(r["tilt_y_deg"] for r in rows)))
    finally:
        br.close()


if __name__ == "__main__":
    main()
