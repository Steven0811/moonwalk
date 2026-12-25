# MicroPython files from the MANGO X4 board (backup)

Copied byte for byte from the board's filesystem on 2026-12-19, before it was re-flashed with `firmware/bus_bridge`
(which replaces MicroPython). The board ran MicroPython v1.29.0 (2026-10-06), machine "MANGO X4 with RP2350".

| File | Bytes |
| --- | --- |
| `mango_ble.py` | 12382 |
| `servo.py` | 2523 (docstring: Hiwonder bus servos on the MANGO BLOCK SS1 header) |

To use them again: flash the vendor MicroPython firmware, then copy the files back (e.g. `mpremote cp`).
