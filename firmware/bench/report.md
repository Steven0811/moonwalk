# Bench report — moonwalk real robot (cad/v7 r1, train/v17 Q1)

## Step 2 — Bus timing (2026-12-15)

**Result: pass.** Full loop (sync write 6 goals + sync read position/speed of 6), host round trip p99 **2.67 ms**
(max 3.31 ms), well under the 10 ms of a 100 Hz loop. The IMU is not connected yet and is **not included**.

### Conditions

| Item | Value |
| --- | --- |
| Host | Laptop, Windows + WSL2 (Linux 6.18.33.2-microsoft-standard-WSL2), Python 3.10.12, pyserial 3.5 |
| Link | USB CDC → MANGO X4-RP2350B running `firmware/bus_bridge` (USB passed into WSL by usbipd); board UART1 (GP8/GP9) → servo bus |
| Bus | 1 Mbps, half duplex, no TX echo on the line (detected at boot); Feetech STS packets |
| Servos | 6 × HD-1910-C001, IDs 1–6, factory settings (mode 4, P/D 32/40), on the assembled robot, torque off at start |
| Supply | Bench supply → buck module → board input; servo-reported voltage 6.0–6.1 V; temperature 27–29 °C |
| Repetitions | 1000 per item, back to back (one item paced at 100 Hz) |
| Code / raw data | `firmware/host/bus_timing.py`, `firmware/bench/bus_timing/20261215_233013/` (CSV per item + `summary.json`) |

Host time = `time.perf_counter()` around one request/reply over USB. Board time = `micros()` on the RP2350 around the
bus traffic only.

### Results (ms)

| Item | Host mean | Host p99 | Host max | Board bus time mean / p99 |
| --- | --- | --- | --- | --- |
| USB round trip only (no bus) | 0.51 | 0.77 | 1.04 | — |
| (a) SYNC WRITE 6 goal positions | 1.01 | 1.27 | 2.34 | 0.269 / 0.273 |
| (b) 6 single READs, position + speed | 2.00 | 2.29 | 2.71 | 1.300 / 1.322 |
| (b) one SYNC READ, position + speed | 1.78 | 2.12 | 2.79 | 1.080 / 1.090 |
| (c) (a) + (b, SYNC READ), back to back | 2.16 | **2.67** | 3.31 | 0.269 + 1.078 / 0.277 + 1.089 |
| (c) same, paced at 100 Hz | 2.27 | 2.66 | 3.50 | same |

- Paced run: loop period mean 10.000 ms, p99 10.005 ms, max 10.051 ms (host busy-waits to the next 10 ms deadline).
- 0 read failures in 5000 reads of 6 servos (every reply arrived and passed its checksum).
- SYNC READ (0x82) works on the HD-1910 and saves 0.22 ms over 6 single reads; use it.
- Bus time alone is 1.35 ms per loop. On the board's side of USB, a loop running on the RP2350 itself would have
  ≈ 8.6 ms of a 10 ms tick free.

### Budget for the 100 Hz loop (host side)

| Part | Time | Source |
| --- | --- | --- |
| write + read over USB/bus | 2.67 ms p99 | measured above |
| IMU read (BMI270, 12 bytes, I2C 400 kHz) | ≈ 0.4 ms | **estimate**, to be measured once the IMU is wired |
| controller + policy (`moonwalk_ref.py`, MLP 35-256-128-64-6) | not measured yet | measure in step 5 |

The simulation's servo latency was 5–10 ms in acceptance and 0–15 ms in the robustness test. The step 3
command-to-motion latency plus this loop time must stay inside that range.

### Findings for later steps

1. **Writing the goal position switches torque on.** All 6 servos had torque enable (reg 40) = 0 before the test and 1
   after the SYNC WRITE of goal positions, with no explicit torque write. The goals were the present positions, so
   nothing moved (largest position change during the run: 4 counts = 0.35°); the script restored reg 40 to 0
   afterwards. Consequence for step 1 and later: **any goal write makes the joint stiff and drives it to that goal**,
   so a goal must never be written before the present position is known.
2. Register 7 reads 253 on all six servos. On Feetech STS servos reg 7 is the return delay (2 µs units → 506 µs),
   but the measured single-read time (≈ 0.22 ms per servo, request and reply included) rules out a 506 µs delay, so
   its meaning on the HD-1910 is unverified. Not changed.
3. Times were measured with WSL2 + usbipd, a USB/IP link that runs over a virtual network. A native Linux host may be
   faster; this result is the upper bound for this laptop and holds only for it.

## Step 2 — rerun after step 1 (2026-12-16)

**Result: pass.** Loop of SYNC WRITE 6 goals + SYNC READ position/speed, torque on, paced at 100 Hz: host p99
**3.02 ms** (max 3.11 ms). With the full status block (temperature, voltage, current, load) read every tick:
p99 **6.12 ms** (max 6.59 ms). Both under 10 ms; IMU still not connected and **not included**.

### Conditions (changes from the first run)

| Item | Value |
| --- | --- |
| Robot | Calibrated (step 1 done: `calibration.yaml`, stand test passed), hung, near the zero pose |
| Torque | **On** for the whole run: the first goal write (goal = present position) switched it on; restored to off afterwards |
| Supply | Bench supply → buck module; servo-reported 6.0–6.1 V, 30–31 °C |
| Host / link | Same laptop, WSL2 + usbipd, `firmware/bus_bridge` |
| Raw data | `firmware/bench/bus_timing/20261216_002751/` |

### Results (ms)

| Item | Host mean | Host p99 | Host max | Board bus time mean |
| --- | --- | --- | --- | --- |
| USB round trip only | 0.72 | 1.10 | 1.31 | — |
| (a) SYNC WRITE 6 goals | 1.34 | 1.69 | 1.86 | 0.269 |
| (b) 6 single READs, position + speed | 2.35 | 2.75 | 2.93 | 1.301 |
| (b) SYNC READ, position + speed | 2.10 | 2.48 | 2.83 | 1.081 |
| (b) SYNC READ, status block 40–70 (31 bytes × 6) | 4.00 | 4.47 | 4.77 | — (raw transaction) |
| (c) write + SYNC READ pos/speed, back to back | 2.44 | 2.78 | 3.14 | 0.270 + 1.078 |
| (c) same, paced at 100 Hz | 2.68 | **3.02** | 3.11 | same |
| (c) write + status block, two transactions, paced at 100 Hz | 5.43 | **6.12** | 6.59 | — |

- Paced runs: period p99 10.010 / 10.007 ms, max 10.069 / 10.055 ms.
- 0 read failures in 6000 reads of 6 servos. Largest |position − goal| while holding: 1 count (0.09°).
- Compared with the first run the USB round trip is ≈ 0.2 ms slower (0.72 vs 0.51 ms mean); bus times on the board
  are identical (0.269 / 1.08 ms), so the difference is on the host/USB side (WSL2 + usbipd), not the bus.

### What this means for the 100 Hz loop

- Position + speed every tick leaves ≈ 7 ms of the 10 ms tick for the IMU (≈ 0.4 ms, estimate) and the controller.
- Reading the full status block every tick costs ≈ 3 ms more (222 reply bytes ≈ 2.2 ms on the bus plus a second USB
  round trip). For steps 4/5 read position + speed every tick and the status block at a lower rate (e.g. one servo per
  tick, or all every 10th tick), or add a single-transaction write + status command to the bridge.

### Incident during this session (2026-12-16, ≈ 00:18)

All six servos stopped answering at once while the robot held the zero pose with torque on; the board itself kept
working (USB-powered). Cause, found by the user: the PH2.0 connector of the servo port (power + data of the bus) had
worked loose; reseating it restored all six (torque off after their power-up). **Secure that connector and add strain
relief before steps 4/5**: a loose connector on the floor drops all torque at once.
