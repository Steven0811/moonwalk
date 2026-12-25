# servo_console — keyboard control for one HD-1910 servo (MANGO X4-RP2350B)

Bring-up tool, moved here from `~/motor/` on 2026-12-15. PlatformIO project for the RP2350B board: the firmware
talks to the serial-bus servos and is driven over USB serial.

| What | Value (from the source, verify on hardware) |
| --- | --- |
| Protocol | Feetech **STS/SMS** packets `FF FF ID LEN INSTR PARAM… CHK`, 16-bit little-endian, BIT15 = sign (sign-magnitude) |
| Bus | Servo port #4/#5 = UART1 (`Serial2`), GP8 TX / GP9 RX, 1 Mbps 8N1, half-duplex; TX echo auto-detected at boot |
| Registers | ID 5, phase 18, mode 33 (factory 4 = position PD), torque enable 40, acc 41, goal pos 42, goal speed 46, torque limit 48, P/D 50/51, lock 55, present pos 56, voltage 62, temperature 63, status 65 |
| Servo supply | Servo port VIN = board input voltage (HD-1910 max 8.4 V) |

Register addresses follow microduck-replica's HD-1910 table; datasheets are in [../docs/](../docs/).

## Build, flash, use

```bash
cd firmware/servo_console
~/.platformio/penv/bin/pio run                 # build
~/.platformio/penv/bin/pio run -t upload       # flash (picotool)
./servo.sh [/dev/ttyACM0]                      # arrow keys step / change step size, ? help, q quit
```

On WSL attach the board first (PowerShell: `usbipd attach --wsl --busid <BUSID>`). Never open the port at 1200 baud
(reboots into BOOTSEL).

Keys (also sent as-is by `servo.sh`): number+Enter go to angle, `a`/`d` step, `c` center, `r` position, `t` torque,
`m` status, `i` select ID, `n` change ID (only one servo on the bus), `v` speed, `g` acceleration, `b` baud,
`x`/`X` scan, `p` bus probe, `?` help.
