# wifi_latency — Wi-Fi round-trip test on the MANGO X4-RP2350B

A minimal firmware for one question: is the board's Wi-Fi fast and steady enough to replace the USB cable of
the host control loop? It sends nothing to the servos and leaves UART1 alone. Flashing it **replaces
`bus_bridge`**, so `servo_ui.py` stops working until bus_bridge is flashed again.

- **Radio:** RM2 module (Infineon CYW43439: 2.4 GHz Wi-Fi 4 and Bluetooth 5.2) on GP36 REG_ON, GP37 DATA,
  GP38 CS and GP39 CLK ([../bus_bridge/include/mango_x4_rp2350b.h](../bus_bridge/include/mango_x4_rp2350b.h)).
  These are the same pins as the Waveshare RP2350B-Plus-W, so its arduino-pico board definition is used. CYW43
  power save is off.
- **Wi-Fi:** by default the board opens its own access point: SSID `moonwalk-lat`, password `moonwalk-lat`,
  channel 6, IP `192.168.4.1`. To make it join an existing 2.4 GHz network instead, copy
  `include/wifi_config.example.h` to `include/wifi_config.h` and set `LAT_WIFI_STA 1` plus the SSID and
  password. `wifi_config.h` is git-ignored.
- **UDP echo, port 5005:** each datagram comes back with the board's receive and send times (µs) appended.
- **USB CDC:** a 32-byte frame starting with `0xA5` is echoed back, as a USB baseline. The line `info` prints
  the mode, IP, channel, RSSI and packet counters.

```bash
cd firmware/wifi_latency && ~/.platformio/penv/bin/pio run      # -> .pio/build/mango_x4_wifi/firmware.uf2
```

Flash it the same way as bus_bridge: put the board into BOOTSEL, copy `firmware.uf2` to the `RP2350` drive
from Windows, then run `usbipd attach --wsl --busid <BUSID>` again.

## Measuring (firmware/host/wifi_latency.py)

```bash
cd firmware/host
python3 wifi_latency.py --info                    # status line over USB: is the AP up, which IP
python3 wifi_latency.py --usb                     # USB baseline: 2000 round trips at 100 Hz
# join the laptop to Wi-Fi "moonwalk-lat", then:
python3 wifi_latency.py --host 192.168.4.1       # Wi-Fi: 2000 round trips at 100 Hz, 32-byte requests
python3 wifi_latency.py --host 192.168.4.1 --n 6000 --label far_2m   # longer run, labelled
```

Each run writes `firmware/bench/wifi_latency/<stamp>_<link>[_label]/`, containing `rtt.csv` and
`summary.json`. The summary holds min, p50, p90, p99, p99.9 and max round trip, lost and late counts (more
than 5, 10, 20 or 50 ms), and the board's own handling time.

Only one request is outstanding at a time, so this measures the latency of a request-reply loop like the
100 Hz control loop. It does not measure throughput.

**WSL2:** UDP from WSL leaves through Windows' NAT and the replies come back the same way. If no reply ever
arrives, check the Windows firewall, or run the script with Windows' own Python (it needs only the standard
library for the Wi-Fi test).

## Going back

Flash [../bus_bridge](../bus_bridge) again, the same way.
