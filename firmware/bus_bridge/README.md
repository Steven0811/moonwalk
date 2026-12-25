# bus_bridge — USB ↔ servo-bus bridge on the MANGO X4-RP2350B

Firmware for the host-side 100 Hz loop: the computer (`firmware/host/`) sends framed commands over USB CDC, the
board turns them into Feetech STS traffic on UART1 (GP8 TX / GP9 RX, 1 Mbps, half duplex) and returns the replies
plus on-board bus timings. Protocol: see the header of [src/main.cpp](src/main.cpp); host driver:
[../host/bridge.py](../host/bridge.py).

The bridge sends nothing to the servos on its own. Note: writing a goal position switches a servo's torque on
(measured, [../bench/report.md](../bench/report.md)).

```bash
cd firmware/bus_bridge && ~/.platformio/penv/bin/pio run       # build -> .pio/build/mango_x4/firmware.uf2
```

Flashing from WSL: the board's BOOTSEL drive is only visible to Windows. Put the board into BOOTSEL (1200-baud
touch with DTR dropped, or hold BOOTSEL while resetting), copy `firmware.uf2` to the `RP2350` drive from Windows,
then `usbipd attach --wsl --busid <BUSID>` again.

Going back to the keyboard tool: flash [../servo_console](../servo_console) the same way.
