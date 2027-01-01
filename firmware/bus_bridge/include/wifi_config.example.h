// Copy to wifi_config.h (git-ignored) and edit. Without wifi_config.h the board opens its own access point with
// the defaults in src/main.cpp (SSID "moonwalk-bridge", password "moonwalk-bridge", channel 6, IP 192.168.4.1).
#pragma once

// 0: the board opens its own access point (the laptop joins it; the laptop loses its other Wi-Fi meanwhile)
// 1: the board joins an existing 2.4 GHz network (station); find its IP over USB (INFO) or in the router
#define BRIDGE_WIFI_STA 0

#define BRIDGE_SSID "moonwalk-bridge"
#define BRIDGE_PASS "moonwalk-bridge"   // >= 8 characters
#define BRIDGE_CHANNEL 6                // access point only
