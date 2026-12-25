"""BMI270 IMU driver on top of any I2C read/write functions (bus_bridge on the robot, MicroPython for tests).

Set-up follows Bosch's BMI270 Sensor API (bmi2.c): soft reset, upload the 8 KB config file
(firmware/vendor/bosch_bmi270/bmi270_config.bin), check INTERNAL_STATUS, then enable the sensors in
performance mode: accelerometer 100 Hz +-2 g, gyroscope 200 Hz +-2000 dps.

Axes are the IMU's own (silkscreen) axes. The mapping to the pelvis frame (+X right, +Y forward, +Z up) is not
known yet: it comes from the IMU calibration with known poses (HANDOFF step 5).
"""

from __future__ import annotations

import math
import pathlib
import struct
import time
from typing import Callable

ADDR = 0x68
CHIP_ID = 0x24
CFG = pathlib.Path(__file__).resolve().parents[1] / "vendor" / "bosch_bmi270" / "bmi270_config.bin"
ACC_LSB_PER_G = 16384.0      # +-2 g
GYR_LSB_PER_DPS = 16.4       # +-2000 dps


class BMI270:
    def __init__(self, write: Callable[[int, int, bytes], bool], read: Callable[[int, int, int], bytes | None],
                 addr: int = ADDR):
        self.w, self.r, self.addr = write, read, addr
        self.ok = False
        self.info: dict = {}

    def _w(self, reg: int, data) -> None:
        data = bytes([data]) if isinstance(data, int) else bytes(data)
        if not self.w(self.addr, reg, data):
            raise OSError(f"BMI270 write 0x{reg:02X} not acknowledged")

    def _r(self, reg: int, n: int = 1) -> bytes:
        b = self.r(self.addr, reg, n)
        if b is None:
            raise OSError(f"BMI270 read 0x{reg:02X} failed")
        return b

    def init(self, chunk: int = 64) -> dict:
        t0 = time.perf_counter()
        chip = self._r(0x00)[0]
        if chip != CHIP_ID:
            raise OSError(f"chip id 0x{chip:02X}, expected 0x{CHIP_ID:02X}")
        cfg = CFG.read_bytes()
        self._w(0x7E, 0xB6)           # soft reset
        time.sleep(0.005)
        self._w(0x7C, 0x00)           # PWR_CONF: advanced power save off
        time.sleep(0.002)
        self._w(0x59, 0x00)           # INIT_CTRL: start upload
        for i in range(0, len(cfg), chunk):
            self._w(0x5B, bytes([(i // 2) & 0x0F, (i // 2) >> 4]))  # INIT_ADDR_0/1 (consecutive registers)
            self._w(0x5E, cfg[i : i + chunk])
        self._w(0x59, 0x01)           # INIT_CTRL: done
        time.sleep(0.03)
        status = self._r(0x21)[0]
        if status & 0x0F != 0x01:
            raise OSError(f"INTERNAL_STATUS 0x{status:02X} (config upload failed)")
        self._w(0x7D, 0x0E)           # PWR_CTRL: acc + gyr + temperature
        self._w(0x40, 0xA8)           # ACC_CONF: 100 Hz, normal filter, performance
        self._w(0x41, 0x00)           # ACC_RANGE: +-2 g
        self._w(0x42, 0xA9)           # GYR_CONF: 200 Hz, normal filter
        self._w(0x43, 0x00)           # GYR_RANGE: +-2000 dps
        self._w(0x7C, 0x02)           # PWR_CONF: performance mode
        time.sleep(0.05)
        self.ok = True
        self.info = {"chip_id": f"0x{chip:02X}", "internal_status": f"0x{status:02X}",
                     "init_s": round(time.perf_counter() - t0, 2), "config_bytes": len(cfg)}
        return self.info

    def read(self) -> dict:
        d = self._r(0x0C, 12)
        ax, ay, az, gx, gy, gz = struct.unpack("<6h", d)
        acc = [ax / ACC_LSB_PER_G, ay / ACC_LSB_PER_G, az / ACC_LSB_PER_G]
        gyr = [gx / GYR_LSB_PER_DPS, gy / GYR_LSB_PER_DPS, gz / GYR_LSB_PER_DPS]
        n = math.sqrt(sum(a * a for a in acc)) or 1.0
        # tilt of the IMU's own z axis from vertical, from gravity only (valid when not accelerating)
        tilt_x = math.degrees(math.atan2(acc[1], acc[2]))   # rotation about the IMU x axis
        tilt_y = math.degrees(math.atan2(-acc[0], math.hypot(acc[1], acc[2])))  # about the IMU y axis
        return {"acc_g": acc, "gyr_dps": gyr, "acc_norm_g": n, "tilt_x_deg": tilt_x, "tilt_y_deg": tilt_y}

    def read_temp(self) -> float:
        return 23.0 + struct.unpack("<h", self._r(0x22, 2))[0] / 512.0
