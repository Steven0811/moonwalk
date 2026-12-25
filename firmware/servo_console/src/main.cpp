// Mango X4 (RP2350B) — keyboard control for a Feetech HD-1910-C001 serial bus servo
//
// The servo uses a half-duplex TTL bus (single signal wire). Plug it straight into the board's
// serial servo port (#4 or #5, GND/VIN/DATA).
// WARNING: servo port VIN = board input voltage. HD-1910 max is 8.4 V — keep the input <= 8.4 V!
// Operate it over the USB serial port (pio device monitor or ./servo.sh); press ? for help.
//
// Protocol: Feetech STS/SMS packets (0xFF 0xFF ID LEN INSTR PARAM... CHK), little-endian.
// Datasheet HD-1910-C001.pdf 7-3/7-4: factory ID 1, 1 Mbps, 8N1; 7-12: factory mode 4 (pure position PD).
// Register addresses follow microduck-replica (HD-1910 memory table verified on hardware):
//   https://github.com/fanhao375/microduck-replica  software/studio/studio/bus/feetech.py

#include <Arduino.h>
#include <Wire.h>

// ===== Hardware =====
// Servo on serial servo port #4 (UART1): GP8 = SS_TX, GP9 = SS_RX (Mango X4-RP2350B pin table)
// Ports #4 and #5 share the same bus; either works.
// GP28/29 = UART0 host port (for ROS2 host) — do not use for the servo.
static constexpr pin_size_t SERVO_TX_PIN = 8;
static constexpr pin_size_t SERVO_RX_PIN = 9;
static SerialUART &Bus = Serial2;  // Serial2 = UART1

// ===== HD-1910 registers =====
static constexpr uint8_t REG_ID            = 5;   // servo ID (EEPROM, kept after power-off)
static constexpr uint8_t REG_PHASE         = 18;  // phase: BIT2 speed unit (1 = 1 step/s, 0 = 50 steps/s), BIT3 speed 0 = max
static constexpr uint8_t REG_MODE          = 33;  // operating mode (factory 4 = pure position PD)
static constexpr uint8_t REG_TORQUE_ENABLE = 40;
static constexpr uint8_t REG_ACC           = 41;
static constexpr uint8_t REG_GOAL_POS      = 42;  // 2 bytes, BIT15 = direction bit (sign-magnitude)
static constexpr uint8_t REG_PWM_SPEED     = 44;  // PWM open-loop speed (mode 3 only) — leave it alone
static constexpr uint8_t REG_GOAL_SPEED    = 46;  // 2 bytes, unit set by phase BIT2
static constexpr uint8_t REG_TORQUE_LIMIT  = 48;  // 2 bytes
static constexpr uint8_t REG_RUN_P         = 50;  // running position-loop P (RAM)
static constexpr uint8_t REG_RUN_D         = 51;  // running position-loop D (RAM)
static constexpr uint8_t REG_LOCK          = 55;  // EEPROM lock: 0 = unlocked (writable), 1 = locked
static constexpr uint8_t REG_PRESENT_POS   = 56;  // 2 bytes, BIT15 = direction bit
static constexpr uint8_t REG_VOLTAGE       = 62;  // 0.1 V
static constexpr uint8_t REG_TEMPERATURE   = 63;  // °C
static constexpr uint8_t REG_STATUS        = 65;  // servo status bits

static constexpr uint8_t INST_PING  = 0x01;
static constexpr uint8_t INST_READ  = 0x02;
static constexpr uint8_t INST_WRITE = 0x03;

static constexpr uint16_t POS_MAX = 4095;

// Baud rates tried by X. Only the factory default (1 Mbps, datasheet 7-4) is scanned.
// To also find servos set to other rates, add e.g. 500000, 250000, 128000, 115200, 76800, 57600, 38400.
static const uint32_t BAUDS[] = {1000000};

// ===== State =====
static uint32_t baud       = 1000000;
static uint8_t  servoId    = 1;
static float    stepDeg    = 5.0f;
static float    targetDeg  = 180.0f;
static bool     torqueOn   = false;
static bool     connected  = false;  // servo state read (target aligned to present position)
static float    speedUnit  = 1.0f;   // steps/s per speed-register unit (from phase BIT2)
static bool     zeroIsMax  = true;   // phase BIT3: speed 0 = max

// ===== Packet I/O =====
static uint8_t lastTx[64];
static size_t  lastTxLen = 0;
static bool    busEcho   = false;  // does the half-duplex line echo our own TX back? (detected at startup)

static void sendPacket(uint8_t id, uint8_t inst, const uint8_t *params, uint8_t n) {
  uint8_t len = n + 2;
  size_t i = 0;
  lastTx[i++] = 0xFF;
  lastTx[i++] = 0xFF;
  lastTx[i++] = id;
  lastTx[i++] = len;
  lastTx[i++] = inst;
  uint8_t sum = id + len + inst;
  for (uint8_t k = 0; k < n; k++) {
    lastTx[i++] = params[k];
    sum += params[k];
  }
  lastTx[i++] = ~sum;
  lastTxLen = i;

  while (Bus.available()) Bus.read();  // drop stale bytes
  Bus.write(lastTx, lastTxLen);
  Bus.flush();
}

static int readByte(uint32_t deadlineUs) {
  while ((int32_t)(deadlineUs - micros()) > 0) {
    if (Bus.available()) return Bus.read();
  }
  return -1;
}

// Read one status packet. If the line echoes, the first frame identical to what we sent is our echo
// and is skipped — but only once: a servo reply can be byte-identical to the request
// (e.g. PING reply with status bit 0x01 = voltage alarm is FF FF 01 02 01 FB, same as the PING itself).
// Returns the parameter length (excluding ERR) and fills params; -1 on failure.
static int readStatus(uint8_t id, uint8_t *params, uint8_t maxParams, uint8_t *err,
                      uint32_t timeoutUs = 3000) {
  uint32_t deadline = micros() + timeoutUs;
  bool echoPending = busEcho;
  for (;;) {
    int b, prev = -1;
    for (;;) {  // sync on 0xFF 0xFF
      b = readByte(deadline);
      if (b < 0) return -1;
      if (prev == 0xFF && b == 0xFF) break;
      prev = b;
    }
    uint8_t frame[64] = {0xFF, 0xFF};
    int rid = readByte(deadline);
    int len = readByte(deadline);
    if (rid < 0 || len < 2 || len > 60) return -1;
    frame[2] = rid;
    frame[3] = len;
    uint8_t sum = rid + len;
    for (int k = 0; k < len; k++) {
      int v = readByte(deadline);
      if (v < 0) return -1;
      frame[4 + k] = v;
      if (k < len - 1) sum += v;
    }
    size_t flen = 4 + len;
    if ((uint8_t)~sum != frame[flen - 1]) continue;  // bad checksum
    if (echoPending && flen == lastTxLen && memcmp(frame, lastTx, flen) == 0) {
      echoPending = false;  // our own echo (skip once)
      continue;
    }
    if (id != 0xFE && rid != id) continue;
    uint8_t n = len - 2;
    if (n > maxParams) n = maxParams;
    memcpy(params, &frame[5], n);
    if (err) *err = frame[4];
    return n;
  }
}

// 16-bit values: little-endian; negatives use BIT15 as a direction bit (not two's complement)
static uint16_t encSm(int32_t v) { return v < 0 ? (0x8000 | (-v & 0x7FFF)) : (v & 0x7FFF); }
static int32_t  decSm(uint16_t v) { return (v & 0x8000) ? -(int32_t)(v & 0x7FFF) : v; }
static void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static uint16_t get16(const uint8_t *p) { return p[0] | (p[1] << 8); }

// Check whether the bus echoes our TX: send a READ to an unused-looking ID and see if the
// exact same bytes come straight back. Doesn't need a servo; any reply comes after the echo.
static void detectEcho() {
  uint8_t p[2] = {REG_PRESENT_POS, 2};
  sendPacket(253, INST_READ, p, 2);
  uint8_t rx[sizeof lastTx];
  size_t n = 0;
  uint32_t deadline = micros() + 2000;
  while (n < lastTxLen) {
    int b = readByte(deadline);
    if (b < 0) break;
    rx[n++] = b;
  }
  busEcho = (n == lastTxLen && memcmp(rx, lastTx, n) == 0);
  delay(5);
  while (Bus.available()) Bus.read();
}

static bool ping(uint8_t id, uint32_t timeoutUs = 3000) {
  uint8_t buf[4], err;
  sendPacket(id, INST_PING, nullptr, 0);
  return readStatus(id, buf, sizeof buf, &err, timeoutUs) >= 0;
}

static bool writeReg(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t n) {
  uint8_t p[16];
  p[0] = addr;
  memcpy(p + 1, data, n);
  sendPacket(id, INST_WRITE, p, n + 1);
  uint8_t buf[4], err = 0;
  if (readStatus(id, buf, sizeof buf, &err) < 0) return false;
  if (err) Serial.printf("  (servo status bits 0x%02X)\n", err);
  return true;
}
static bool write8(uint8_t id, uint8_t addr, uint8_t v) { return writeReg(id, addr, &v, 1); }
static bool write16(uint8_t id, uint8_t addr, uint16_t v) {
  uint8_t d[2];
  put16(d, v);
  return writeReg(id, addr, d, 2);
}

static bool readReg(uint8_t id, uint8_t addr, uint8_t *out, uint8_t n) {
  uint8_t p[2] = {addr, n};
  sendPacket(id, INST_READ, p, 2);
  uint8_t err;
  return readStatus(id, out, n, &err) == n;
}
static bool read8(uint8_t id, uint8_t addr, uint8_t &v) { return readReg(id, addr, &v, 1); }
static bool read16(uint8_t id, uint8_t addr, uint16_t &v) {
  uint8_t d[2];
  if (!readReg(id, addr, d, 2)) return false;
  v = get16(d);
  return true;
}

static bool readPos(uint8_t id, int32_t &pos) {
  uint16_t raw;
  if (!read16(id, REG_PRESENT_POS, raw)) return false;
  pos = decSm(raw);
  return true;
}

// ===== Angle conversion =====
static uint16_t degToPos(float deg) {
  long p = lroundf(deg * 4096.0f / 360.0f);
  return constrain(p, 0, POS_MAX);
}
static float posToDeg(int32_t pos) { return pos * 360.0f / 4096.0f; }

// ===== Servo operations =====

// Connect: read phase (speed unit), torque state and present position; align target to present position
// quiet = true: used by the automatic retries, so a missing servo doesn't flood the terminal
static bool connectServo(bool quiet = false) {
  connected = false;
  if (!ping(servoId)) {
    if (!quiet) Serial.printf("ID %u not responding — press X to scan\n", servoId);
    return false;
  }
  uint8_t phase = 0, torque = 0;
  if (read8(servoId, REG_PHASE, phase)) {
    speedUnit = (phase & 0x04) ? 1.0f : 50.0f;
    zeroIsMax = phase & 0x08;
  } else if (!quiet) {
    Serial.println("Failed to read phase; assuming speed unit 1 step/s");
  }
  if (read8(servoId, REG_TORQUE_ENABLE, torque)) torqueOn = torque;
  int32_t pos;
  if (!readPos(servoId, pos)) {
    if (!quiet) Serial.println("Failed to read position");
    return false;
  }
  targetDeg = constrain(posToDeg(pos), 0.0f, 360.0f);
  connected = true;
  uint8_t volt;
  if (read8(servoId, REG_VOLTAGE, volt) && volt > 84) {
    Serial.printf("!!! WARNING: servo supply is %.1f V — HD-1910 max is 8.4 V. Turn the power off and use 6-8.4 V !!!\n",
                  volt / 10.0f);
  }
  Serial.printf("Connected to ID %u: at %.1f deg (pos %ld), torque %s, speed unit %.0f steps/s\n",
                servoId, posToDeg(pos), pos, torqueOn ? "on" : "off", speedUnit);
  return true;
}

// Before enabling torque, set the goal to the present position so the servo doesn't jump to an old goal
static void setTorque(bool on) {
  if (on) {
    int32_t pos;
    if (!readPos(servoId, pos)) {
      Serial.println("Cannot read present position; torque not enabled");
      return;
    }
    uint16_t goal = constrain(pos, 0, POS_MAX);
    if (!write16(servoId, REG_GOAL_POS, encSm(goal))) {
      Serial.println("Failed to write goal; torque not enabled");
      return;
    }
    targetDeg = posToDeg(goal);
  }
  bool ok = write8(servoId, REG_TORQUE_ENABLE, on ? 1 : 0);
  if (ok) torqueOn = on;
  Serial.printf("Torque %s %s\n", on ? "ON (holding present position)" : "OFF (can be turned by hand)",
                ok ? "" : "— no response!");
}

static void moveTo(float deg) {
  if (!connected && !connectServo()) return;  // never move before reading the present position
  deg = constrain(deg, 0.0f, 360.0f);
  uint16_t pos = degToPos(deg);
  bool ok = write16(servoId, REG_GOAL_POS, encSm(pos));
  if (ok) targetDeg = posToDeg(pos);
  else connected = false;  // lost the servo: let loop() reconnect automatically
  if (ok && !torqueOn) {  // goal is already the new target, so enabling torque moves there
    if (write8(servoId, REG_TORQUE_ENABLE, 1)) torqueOn = true;
  }
  Serial.printf("-> goal %.1f deg (pos %u) %s\n", posToDeg(pos), pos, ok ? "OK" : "— no response!");
}

// Speed input is in steps/s (4096 steps = 360 deg); 0 = unlimited
static void setSpeed(long stepsPerSec) {
  uint16_t reg;
  if (stepsPerSec <= 0) {
    reg = zeroIsMax ? 0 : (uint16_t)(3000 / speedUnit);
  } else {
    reg = constrain(lroundf(stepsPerSec / speedUnit), 1L, 32767L);
  }
  bool ok = write16(servoId, REG_GOAL_SPEED, encSm(reg));
  Serial.printf("Speed -> %s (register 46 = %u) %s\n",
                stepsPerSec <= 0 ? "unlimited" : String(stepsPerSec).c_str(), reg,
                ok ? "" : "— no response!");
  Serial.println("Note: factory mode 4 (pure position PD) may ignore the speed setting");
}

static void setAcc(long v) {
  uint8_t a = constrain(v, 0L, 254L);
  bool ok = write8(servoId, REG_ACC, a);
  Serial.printf("Acceleration -> %u (0 = max) %s\n", a, ok ? "" : "— no response!");
}

static void reportPos() {
  int32_t pos;
  if (readPos(servoId, pos))
    Serial.printf("Present position %ld = %.1f deg (goal %.1f deg)\n", pos, posToDeg(pos), targetDeg);
  else
    Serial.println("Failed to read position: no response");
}

static void printInfo() {
  uint8_t mode, phase, acc, p, d, volt, temp, status, torque;
  uint16_t speed, limit;
  Serial.printf("===== ID %u status =====\n", servoId);
  if (read8(servoId, REG_MODE, mode))
    Serial.printf("  Mode (33)          : %u%s\n", mode,
                  mode == 4 ? " (pure position PD, factory default)" : mode == 0 ? " (angle servo)" : "");
  if (read8(servoId, REG_PHASE, phase))
    Serial.printf("  Phase (18)         : 0x%02X -> speed unit %s steps/s, speed 0 %s\n", phase,
                  (phase & 0x04) ? "1" : "50", (phase & 0x08) ? "= max" : "!= max");
  if (read8(servoId, REG_TORQUE_ENABLE, torque)) Serial.printf("  Torque enable (40) : %u\n", torque);
  if (read8(servoId, REG_ACC, acc)) Serial.printf("  Acceleration (41)  : %u\n", acc);
  if (read16(servoId, REG_GOAL_SPEED, speed))
    Serial.printf("  Speed (46)         : %ld (= %.0f steps/s)\n", decSm(speed), decSm(speed) * speedUnit);
  if (read16(servoId, REG_TORQUE_LIMIT, limit)) Serial.printf("  Torque limit (48)  : %u\n", limit);
  if (read8(servoId, REG_RUN_P, p) && read8(servoId, REG_RUN_D, d))
    Serial.printf("  Running P/D (50/51): %u / %u\n", p, d);
  if (read8(servoId, REG_VOLTAGE, volt)) Serial.printf("  Voltage (62)       : %.1f V\n", volt / 10.0f);
  if (read8(servoId, REG_TEMPERATURE, temp)) Serial.printf("  Temperature (63)   : %u C\n", temp);
  if (read8(servoId, REG_STATUS, status))
    Serial.printf("  Status bits (65)   : 0x%02X%s\n", status,
                  status ? " (alarm: bit0 voltage/1 encoder/2 temperature/3 current/5 load)" : "");
  reportPos();
}

static void scanIds() {
  Serial.printf("Scanning IDs 0-253 @ %lu bps ...\n", baud);
  int found = 0;
  for (int id = 0; id <= 253; id++) {
    if (ping(id, 2000)) {
      Serial.printf("  Found servo ID %d\n", id);
      if (!found) servoId = id;
      found++;
    }
  }
  Serial.printf("Done, %d found%s\n", found, found ? " (selected the first one)" : "");
  if (found) connectServo();
}

// Change the servo's own ID (stored in EEPROM).
// Only allowed when exactly one servo is on the bus, so servos sharing an ID can't all be changed at once.
static void changeId(long newId) {
  if (newId < 0 || newId > 253) {
    Serial.println("New ID must be 0-253");
    return;
  }

  Serial.printf("Checking the bus @ %lu bps (only one servo may be connected) ...\n", baud);
  int found = 0, oldId = -1;
  for (int id = 0; id <= 253; id++) {
    if (ping(id, 2000)) {
      Serial.printf("  Found servo ID %d\n", id);
      if (oldId < 0) oldId = id;
      found++;
    }
  }
  if (found == 0) {
    Serial.println("No servo found — check wiring and power. ID not changed");
    return;
  }
  if (found > 1) {
    Serial.println("More than one servo on the bus. Disconnect the others and try again. ID not changed");
    return;
  }
  if (oldId == newId) {
    Serial.printf("Servo is already ID %d\n", oldId);
    servoId = oldId;
    connectServo();
    return;
  }

  Serial.printf("Changing ID %d -> %ld ...\n", oldId, newId);
  if (!write8(oldId, REG_LOCK, 0)) {
    Serial.println("Failed to unlock EEPROM. ID not changed");
    return;
  }
  // The reply to the ID write may come from either the old or the new ID, so don't wait for it
  uint8_t p[2] = {REG_ID, (uint8_t)newId};
  sendPacket(oldId, INST_WRITE, p, 2);
  delay(20);
  while (Bus.available()) Bus.read();

  bool locked = write8(newId, REG_LOCK, 1);  // re-lock using the NEW ID
  if (!ping(newId)) {
    Serial.printf("New ID %ld does not respond. Press x to scan and check\n", newId);
    if (ping(oldId)) {
      Serial.printf("Servo still answers as ID %d; re-locking EEPROM\n", oldId);
      write8(oldId, REG_LOCK, 1);
    }
    return;
  }
  Serial.printf("ID changed: %d -> %ld%s\n", oldId, newId,
                locked ? "" : " (warning: EEPROM re-lock not confirmed)");
  servoId = newId;
  connectServo();
}

// Bus diagnostics: show the idle level of the data line and every raw byte received after a PING,
// to tell "servo replies but the data is bad" from "nothing comes back at all".
static void probeBus() {
  Serial.printf("===== Bus probe @ %lu bps, ID %u =====\n", baud, servoId);

  // 1. Idle level of the RX pin (the line idles HIGH; LOW means shorted / pulled down / no bus power)
  while (Bus.available()) Bus.read();
  int high = 0;
  for (int i = 0; i < 1000; i++) {
    high += gpio_get(SERVO_RX_PIN);
    delayMicroseconds(1);
  }
  Serial.printf("Idle RX level (GP%u): %d/1000 samples HIGH -> %s\n", SERVO_RX_PIN, high,
                high > 990 ? "OK (idle high)" : high < 10 ? "STUCK LOW (short, wiring, or bus side unpowered)"
                                                          : "TOGGLING (noise or someone else is talking)");

  // 2. Send PING to the selected ID, then to broadcast (0xFE), and dump every byte that comes back
  const uint8_t targets[] = {servoId, 0xFE};
  for (uint8_t id : targets) {
    sendPacket(id, INST_PING, nullptr, 0);
    uint8_t rx[128];
    size_t n = 0;
    uint32_t deadline = micros() + 10000;  // listen for 10 ms
    while (n < sizeof rx) {
      int b = readByte(deadline);
      if (b < 0) break;
      rx[n++] = b;
    }

    Serial.printf("\nTX PING to %s:", id == 0xFE ? "broadcast 0xFE" : String(id).c_str());
    for (size_t k = 0; k < lastTxLen; k++) Serial.printf(" %02X", lastTx[k]);
    Serial.printf("\nRX %u byte(s):", (unsigned)n);
    for (size_t k = 0; k < n; k++) Serial.printf(" %02X", rx[k]);
    Serial.println();

    // Classify what came back
    size_t start = 0;
    if (n >= lastTxLen && memcmp(rx, lastTx, lastTxLen) == 0) {
      Serial.println("  -> first bytes are our own echo");
      start = lastTxLen;
    }
    bool validReply = false, sawHeader = false;
    for (size_t k = start; k + 5 < n + 1 && k + 1 < n; k++) {
      if (rx[k] != 0xFF || rx[k + 1] != 0xFF) continue;
      sawHeader = true;
      if (k + 4 >= n) break;
      uint8_t len = rx[k + 3];
      if (len < 2 || k + 4 + len > n) continue;
      uint8_t sum = 0;
      for (size_t j = k + 2; j < k + 3 + len; j++) sum += rx[j];
      if ((uint8_t)~sum == rx[k + 3 + len]) {
        Serial.printf("  -> VALID reply from ID %u, status 0x%02X\n", rx[k + 2], rx[k + 4]);
        validReply = true;
      } else {
        Serial.printf("  -> reply header found but CHECKSUM WRONG (data corrupted)\n");
      }
    }
    if (n == 0)
      Serial.println("  -> NOTHING received (not even our echo)");
    else if (start == n)
      Serial.println("  -> only our own echo, the servo did NOT answer");
    else if (!validReply && !sawHeader)
      Serial.println("  -> bytes received but no valid packet (garbage: wrong baud, noise, or two servos talking at once)");
    delay(5);
  }
  while (Bus.available()) Bus.read();
  Serial.printf("\nLine echoes our TX: %s\n", busEcho ? "yes" : "no");
}

// ===== I2C / IMU probe =====
// The MPU6050 module is optional on the RP2350B board ("non-standard, solder on if needed"; manual p. 8);
// the manual does not say which I2C bus it uses, so try every I2C pin pair in the pin table.
// Does not touch the servo bus.
static void scanI2c() {
  struct Bus_ { TwoWire *w; pin_size_t sda, scl; const char *name; };
  const Bus_ buses[] = {
      {&Wire, 20, 21, "I2C0 GP20/GP21"},
      {&Wire1, 10, 11, "I2C1 GP10/GP11"},
      {&Wire1, 26, 27, "I2C1 GP26/GP27 (TFT)"},
  };
  Serial.println("===== I2C scan (100 kHz) =====");
  for (const Bus_ &b : buses) {
    // External pull-ups? With the weak internal pull-down on, a line reading HIGH is pulled up on the board.
    pinMode(b.sda, INPUT_PULLDOWN);
    pinMode(b.scl, INPUT_PULLDOWN);
    delay(2);
    int sdaHi = digitalRead(b.sda), sclHi = digitalRead(b.scl);
    Serial.printf("%s: pull-up SDA %s, SCL %s\n", b.name, sdaHi ? "yes" : "NO", sclHi ? "yes" : "NO");
    if (!sdaHi || !sclHi) {
      Serial.println("  skipped (no pull-up: nothing on this bus, or line held low)");
      continue;
    }
    b.w->end();
    b.w->setSDA(b.sda);
    b.w->setSCL(b.scl);
    b.w->setClock(100000);
    b.w->begin();
    b.w->setTimeout(10, true);
    int found = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
      b.w->beginTransmission(a);
      if (b.w->endTransmission() != 0) continue;
      found++;
      Serial.printf("  device at 0x%02X", a);
      // WHO_AM_I: MPU6050 reg 0x75 = 0x68 (MPU6500 0x70, MPU9250 0x71); BMI270 reg 0x00 = 0x24
      const uint8_t regs[] = {0x75, 0x00};
      for (uint8_t r : regs) {
        b.w->beginTransmission(a);
        b.w->write(r);
        if (b.w->endTransmission(false) == 0 && b.w->requestFrom(a, (uint8_t)1) == 1)
          Serial.printf("  reg 0x%02X = 0x%02X", r, b.w->read());
      }
      Serial.println();
    }
    b.w->end();
    // Hand the pins back as plain inputs: on the RP2350 a pin keeps its I2C function after end(), and two pin
    // pairs routed to the same I2C block corrupt each other's transfers (measured 2026-12-19: GP4/GP5 left on I2C0
    // made every BMI270 read on GP20/GP21 fail, while the address scan still found it)
    pinMode(b.sda, INPUT);
    pinMode(b.scl, INPUT);
    Serial.printf("  %d device(s)\n", found);
  }
  pinMode(25, INPUT_PULLDOWN);
  delay(2);
  Serial.printf("IMU_INT (GP25) level with pull-down: %d\n", digitalRead(25));
}

static void setBaud(uint32_t b) {
  baud = b;
  Bus.end();
  Bus.begin(baud);
  detectEcho();
}

// Scan every baud rate and every ID, list all servos found, then switch to the first one
static void scanAll() {
  int total = 0, firstId = -1, bauds = 0;
  uint32_t firstBaud = 0;
  for (uint32_t b : BAUDS) {
    setBaud(b);
    Serial.printf("Trying %lu bps ...\n", b);
    int here = 0;
    for (int id = 0; id <= 253; id++) {
      if (ping(id, 2000)) {
        Serial.printf("  Found servo ID %d @ %lu bps\n", id, b);
        if (firstId < 0) { firstId = id; firstBaud = b; }
        here++;
      }
    }
    if (here) bauds++;
    total += here;
  }
  if (!total) {
    setBaud(1000000);
    Serial.println("No servo found at any baud rate — check wiring and power. Back to 1000000 bps");
    return;
  }
  Serial.printf("Done, %d servo(s) found\n", total);
  if (bauds > 1)
    Serial.println("Note: servos use different baud rates; only one baud rate can be used at a time");
  setBaud(firstBaud);
  servoId = firstId;
  Serial.printf("Switched to ID %d @ %lu bps\n", firstId, firstBaud);
  connectServo();
}

static void printHelp() {
  Serial.println();
  Serial.println("===== HD-1910 keyboard control =====");
  Serial.println("  number + Enter  go to angle (0-360, 180 = center)");
  Serial.println("  a / d           step counter-clockwise / clockwise");
  Serial.println("  + / -           change step size (1/5/15/45 deg)");
  Serial.println("  c               go to center (180 deg)");
  Serial.println("  r               read present position");
  Serial.println("  t               toggle torque (holds present position when enabled)");
  Serial.println("  m               show servo status (mode, speed unit, P/D, voltage, temperature...)");
  Serial.println("  i               select which servo ID to control (then number + Enter)");
  Serial.println("  n               change the servo's own ID (then number + Enter; only one servo connected)");
  Serial.println("  v               set speed in steps/s (then number + Enter, 0 = unlimited)");
  Serial.println("  g               set acceleration (then number + Enter, 0 = max)");
  Serial.println("  b               set baud rate (then number + Enter)");
  Serial.println("  x               scan IDs at current baud rate");
  Serial.println("  X               scan all IDs @ 1000000 bps and switch to that baud rate");
  Serial.println("  p               probe the bus: show raw bytes received after a PING (diagnostics)");
  Serial.println("  I               scan the I2C buses for an IMU (MPU6050 / BMI270)");
  Serial.println("  ?               show this help");
  Serial.printf("Current: ID %u, %lu bps, step %.0f deg, torque %s\n", servoId, baud, stepDeg,
                torqueOn ? "on" : "off");
}

// ===== Keyboard input =====
static char lineBuf[16];
static size_t lineLen = 0;
static char pending = 0;  // 'i' / 'n' / 'v' / 'g' / 'b': waiting for a number

static void handleNumber(long v) {
  switch (pending) {
    case 'i':
      if (v < 0 || v > 253) { Serial.println("ID must be 0-253"); break; }
      servoId = v;
      connectServo();
      break;
    case 'n': changeId(v); break;
    case 'v': setSpeed(v); break;
    case 'g': setAcc(v); break;
    case 'b':
      setBaud(v);
      Serial.printf("Baud rate set to %lu\n", baud);
      connectServo();
      break;
    default:
      moveTo(v);
  }
  pending = 0;
}

static void handleKey(char ch) {
  if (ch == '\r' || ch == '\n') {
    if (lineLen) {
      Serial.println();
      lineBuf[lineLen] = 0;
      handleNumber(atol(lineBuf));
      lineLen = 0;
    }
    return;
  }
  if (ch == '\b' || ch == 0x7F) {
    if (lineLen) { lineLen--; Serial.print("\b \b"); }
    return;
  }
  if (isdigit(ch) && lineLen < sizeof lineBuf - 1) {
    lineBuf[lineLen++] = ch;
    Serial.print(ch);  // echo
    return;
  }
  static const float steps[] = {1, 5, 15, 45};
  static int stepIdx = 1;
  switch (ch) {
    case 'a':  // make sure the present position is known so steps start from it
      if (connected || connectServo()) moveTo(targetDeg - stepDeg);
      break;
    case 'd':
      if (connected || connectServo()) moveTo(targetDeg + stepDeg);
      break;
    case '+': case '=':
      stepIdx = min(stepIdx + 1, 3); stepDeg = steps[stepIdx];
      Serial.printf("Step %.0f deg\n", stepDeg); break;
    case '-': case '_':
      stepIdx = max(stepIdx - 1, 0); stepDeg = steps[stepIdx];
      Serial.printf("Step %.0f deg\n", stepDeg); break;
    case 'c': moveTo(180); break;
    case 'r': reportPos(); break;
    case 't': setTorque(!torqueOn); break;
    case 'm': printInfo(); break;
    case 'p': probeBus(); break;
    case 'I': scanI2c(); break;
    case 'i': pending = 'i'; Serial.print("ID = "); break;
    case 'n': pending = 'n'; Serial.print("New ID for the servo = "); break;
    case 'v': pending = 'v'; Serial.print("Speed (steps/s) = "); break;
    case 'g': pending = 'g'; Serial.print("Acceleration = "); break;
    case 'b': pending = 'b'; Serial.print("Baud = "); break;
    case 'x': scanIds(); break;
    case 'X': scanAll(); break;
    case '?': case 'h': printHelp(); break;
    default: break;
  }
}

void setup() {
  Serial.begin(115200);
  // Send output even when the host hasn't raised DTR (bash/stty can't set DTR, so servo.sh would see nothing)
  Serial.ignoreFlowControl();
  Bus.setTX(SERVO_TX_PIN);
  Bus.setRX(SERVO_RX_PIN);
  Bus.setFIFOSize(256);
  Bus.begin(baud);

  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);  // wait for the USB serial connection

  detectEcho();
  printHelp();
  Serial.printf("Bus echo: %s\n", busEcho ? "yes (own TX is heard back)" : "no");

  // Board and servo power up together, but the servo can take longer to boot: retry for up to 3 s.
  // connectServo is read-only: it does not change the servo's torque, goal or speed.
  uint32_t t1 = millis();
  while (!connectServo(true) && millis() - t1 < 3000) delay(100);
  if (!connected)
    Serial.printf("ID %u not responding yet — retrying every second in the background (or press X to scan)\n",
                  servoId);
}

void loop() {
  while (Serial.available()) handleKey((char)Serial.read());

  // Not connected (servo not ready at boot, or lost later): retry quietly once a second.
  // Skipped while the user is typing a number so the retry never interrupts input.
  static uint32_t lastTry = 0;
  if (!connected && lineLen == 0 && pending == 0 && millis() - lastTry >= 1000) {
    lastTry = millis();
    connectServo(true);
  }
}
