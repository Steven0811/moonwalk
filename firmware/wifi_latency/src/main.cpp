// Mango X4 (RP2350B + RM2) — minimal Wi-Fi round-trip latency test (no servo traffic, nothing on UART1)
//
// UDP echo on port 5005: every datagram is sent straight back with 8 bytes appended:
//   t_rx_us u32 (micros() when the datagram was read), t_tx_us u32 (micros() just before it is sent back),
// so the host can subtract the board's own handling time from the round trip.
// USB CDC: a 32-byte frame starting with 0xA5 is echoed back unchanged (USB baseline, as bus_bridge PING);
// a line "info\n" prints one status line (mode, SSID, IP, channel, RSSI, counters).
// CYW43 power save is off (arduino-pico calls noLowPowerMode() in begin() and softAP()).
//
// Host side: ../host/wifi_latency.py

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#if __has_include("wifi_config.h")
#include "wifi_config.h"
#endif
#ifndef LAT_WIFI_STA
#define LAT_WIFI_STA 0
#endif
#ifndef LAT_SSID
#define LAT_SSID "moonwalk-lat"
#endif
#ifndef LAT_PASS
#define LAT_PASS "moonwalk-lat"
#endif
#ifndef LAT_CHANNEL
#define LAT_CHANNEL 6
#endif

static constexpr uint16_t UDP_PORT = 5005;
static constexpr size_t MAX_DGRAM = 512;
static constexpr size_t USB_FRAME = 32;

static WiFiUDP udp;
static uint8_t buf[MAX_DGRAM + 8];
static uint32_t nUdp = 0, nUsb = 0, nTooBig = 0;
static bool netUp = false;

static void putU32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

static void startWifi() {
#if LAT_WIFI_STA
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("moonwalk-lat");
  WiFi.begin(LAT_SSID, LAT_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(100);
  netUp = WiFi.status() == WL_CONNECTED;
#else
  netUp = WiFi.softAP(LAT_SSID, LAT_PASS, LAT_CHANNEL);
#endif
  if (netUp) udp.begin(UDP_PORT);
}

static void printInfo() {
#if LAT_WIFI_STA
  IPAddress ip = WiFi.localIP();
  Serial.printf("info mode=sta ssid=%s up=%d ip=%s rssi=%d channel=%d",
                LAT_SSID, (int)(WiFi.status() == WL_CONNECTED), ip.toString().c_str(), (int)WiFi.RSSI(),
                (int)WiFi.channel());
#else
  IPAddress ip = WiFi.softAPIP();
  Serial.printf("info mode=ap ssid=%s up=%d ip=%s channel=%d stations=%d", LAT_SSID, (int)netUp,
                ip.toString().c_str(), LAT_CHANNEL, (int)WiFi.softAPgetStationNum());
#endif
  Serial.printf(" port=%u udp=%lu usb=%lu too_big=%lu uptime_ms=%lu\n", UDP_PORT, (unsigned long)nUdp,
                (unsigned long)nUsb, (unsigned long)nTooBig, (unsigned long)millis());
}

void setup() {
  Serial.begin(115200);
  startWifi();
}

static uint8_t ubuf[64];
static size_t ulen = 0;

static void pollUsb() {
  while (Serial.available() && ulen < sizeof(ubuf)) ubuf[ulen++] = Serial.read();
  while (ulen) {
    if (ubuf[0] == 0xA5) {                       // echo frame
      if (ulen < USB_FRAME) return;
      Serial.write(ubuf, USB_FRAME);
      nUsb++;
      memmove(ubuf, ubuf + USB_FRAME, ulen - USB_FRAME);
      ulen -= USB_FRAME;
    } else {                                     // text command, up to '\n'
      uint8_t *nl = (uint8_t *)memchr(ubuf, '\n', ulen);
      if (!nl) {
        if (ulen == sizeof(ubuf)) ulen = 0;      // garbage: drop
        return;
      }
      size_t n = nl - ubuf + 1;
      if (n >= 4 && memcmp(ubuf, "info", 4) == 0) printInfo();
      memmove(ubuf, ubuf + n, ulen - n);
      ulen -= n;
    }
  }
}

void loop() {
  if (netUp) {
    int n = udp.parsePacket();
    if (n > 0) {
      uint32_t trx = micros();
      if ((size_t)n > MAX_DGRAM) {
        nTooBig++;
        udp.flush();
      } else {
        int got = udp.read(buf, n);
        putU32(buf + got, trx);
        putU32(buf + got + 4, micros());
        udp.beginPacket(udp.remoteIP(), udp.remotePort());
        udp.write(buf, got + 8);
        udp.endPacket();
        nUdp++;
      }
    }
  }
  pollUsb();
}
