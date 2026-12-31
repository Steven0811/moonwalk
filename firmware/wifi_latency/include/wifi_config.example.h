// Copy to wifi_config.h (git-ignored) and edit. Without wifi_config.h the board opens its own access point with
// the defaults in src/main.cpp (SSID "moonwalk-lat", password "moonwalk-lat", channel 6).
#pragma once

// 0: the board opens its own access point (the laptop joins it; the laptop loses its other Wi-Fi meanwhile)
// 1: the board joins an existing 2.4 GHz network (station)
#define LAT_WIFI_STA 0

#define LAT_SSID "moonwalk-lat"
#define LAT_PASS "moonwalk-lat"   // >= 8 characters
#define LAT_CHANNEL 6             // access point only
