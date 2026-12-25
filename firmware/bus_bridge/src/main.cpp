// Mango X4 (RP2350B) — USB <-> Feetech serial-bus bridge for the moonwalk host loop
//
// The host (firmware/host/) runs the control loop and speaks a small framed protocol over USB CDC;
// this firmware turns each frame into servo-bus traffic on UART1 (GP8/GP9, 1 Mbps, half duplex) and
// reports on-board timings in microseconds so bus time and USB time can be told apart.
//
// Frame, both directions:  A5 5A CMD LEN PAYLOAD[LEN] CHK      CHK = ~(CMD + LEN + sum(PAYLOAD)) & 0xFF
// Replies use CMD | 0x80. A bad or unknown frame is answered with CMD 0xFF, payload [error code].
//
//   0x01 RAW    payload: expect_n, timeout_ms, servo packet...      (host builds the whole servo packet)
//               reply:   status (0 ok, 1 timeout), t_us u32, received bytes (own echo removed)
//   0x02 CYCLE  payload: flags, n, id[n], goal u16[n] if flags&1
//                 flags bit0: sync write goal position (reg 42, 2 bytes, sign-magnitude) to the n ids
//                 flags bit1: read present position + speed (reg 56, 4 bytes) of the n ids
//                 flags bit2: use SYNC READ (0x82) for that read instead of n single reads
//               reply:   t_write_us u32, t_read_us u32, n_ok u8, then per id: ok u8, pos u16, speed u16 (raw)
//   0x03 PING   payload: anything (echoed back) — USB round-trip baseline, no bus traffic
//   0x04 INFO   reply:   bus echo u8, baud u32
//   0x05 I2C_WRITE payload: addr, reg, data...   reply: status (0 ok, else Wire endTransmission code)
//   0x06 I2C_READ  payload: addr, reg, n         reply: status (0 ok, 1 address/register NACK, 2 short read), data[n]
//               I2C0 on GP20 SDA / GP21 SCL, 400 kHz (the BMI270 IMU at 0x68). The host does the IMU set-up.
//
// Servo packets: Feetech STS/SMS, FF FF ID LEN INSTR PARAM... CHK, 16-bit little-endian, BIT15 = sign.
// Never sends anything to the servos on its own (no traffic until the host asks).

#include <Arduino.h>
#include <Wire.h>

static constexpr pin_size_t SERVO_TX_PIN = 8;
static constexpr pin_size_t SERVO_RX_PIN = 9;
static SerialUART &Bus = Serial2;  // UART1
static constexpr uint32_t BAUD = 1000000;
static constexpr pin_size_t I2C_SDA_PIN = 20;  // I2C0 (pin table of the RP2350B board)
static constexpr pin_size_t I2C_SCL_PIN = 21;
static constexpr uint32_t I2C_HZ = 400000;

static constexpr uint8_t REG_GOAL_POS    = 42;
static constexpr uint8_t REG_PRESENT_POS = 56;  // 56-57 position, 58-59 speed
static constexpr uint8_t INST_READ       = 0x02;
static constexpr uint8_t INST_SYNC_READ  = 0x82;
static constexpr uint8_t INST_SYNC_WRITE = 0x83;
static constexpr uint8_t BROADCAST       = 0xFE;
static constexpr uint8_t MAX_IDS         = 16;
static constexpr uint32_t READ_TIMEOUT_US = 3000;

static bool busEcho = false;
static uint8_t lastTx[128];
static size_t lastTxLen = 0;

// ===== Servo bus =====
static void busSendRaw(const uint8_t *p, size_t n) {
  memcpy(lastTx, p, n);
  lastTxLen = n;
  while (Bus.available()) Bus.read();
  Bus.write(p, n);
  Bus.flush();  // returns when the last stop bit has left
}

static void busSend(uint8_t id, uint8_t inst, const uint8_t *params, uint8_t n) {
  uint8_t pkt[128];
  size_t i = 0;
  uint8_t len = n + 2;
  pkt[i++] = 0xFF;
  pkt[i++] = 0xFF;
  pkt[i++] = id;
  pkt[i++] = len;
  pkt[i++] = inst;
  uint8_t sum = id + len + inst;
  for (uint8_t k = 0; k < n; k++) {
    pkt[i++] = params[k];
    sum += params[k];
  }
  pkt[i++] = ~sum;
  busSendRaw(pkt, i);
}

static int readByte(uint32_t deadline) {
  while ((int32_t)(deadline - micros()) > 0) {
    if (Bus.available()) return Bus.read();
  }
  return -1;
}

// Remove our own echo (if the line echoes) — it arrives during/just after TX
static bool skipEcho(uint32_t deadline) {
  if (!busEcho) return true;
  for (size_t k = 0; k < lastTxLen; k++)
    if (readByte(deadline) < 0) return false;
  return true;
}

// Read one status packet after the echo was skipped. Returns param count (without ERR), -1 on failure.
static int readStatus(uint8_t *rid, uint8_t *params, uint8_t maxParams, uint32_t deadline) {
  int b, prev = -1;
  for (;;) {
    b = readByte(deadline);
    if (b < 0) return -1;
    if (prev == 0xFF && b == 0xFF) break;
    prev = b;
  }
  int id = readByte(deadline);
  if (id == 0xFF) id = readByte(deadline);  // tolerate a third 0xFF
  int len = readByte(deadline);
  if (id < 0 || len < 2 || len > 60) return -1;
  uint8_t buf[64];
  uint8_t sum = id + len;
  for (int k = 0; k < len; k++) {
    int v = readByte(deadline);
    if (v < 0) return -1;
    buf[k] = v;
    if (k < len - 1) sum += v;
  }
  if ((uint8_t)~sum != buf[len - 1]) return -1;
  int n = len - 2;  // buf[0] = ERR, params follow, last = CHK
  if (n > maxParams) n = maxParams;
  memcpy(params, buf + 1, n);
  *rid = id;
  return n;
}

// ===== USB framing =====
static void sendFrame(uint8_t cmd, const uint8_t *p, uint8_t n) {
  uint8_t out[260];
  size_t i = 0;
  out[i++] = 0xA5;
  out[i++] = 0x5A;
  out[i++] = cmd;
  out[i++] = n;
  uint8_t sum = cmd + n;
  for (uint8_t k = 0; k < n; k++) {
    out[i++] = p[k];
    sum += p[k];
  }
  out[i++] = ~sum;
  Serial.write(out, i);
  Serial.flush();
}

static void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static void put16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }

static void sendError(uint8_t code) { sendFrame(0xFF, &code, 1); }

// ===== Commands =====
static void cmdRaw(const uint8_t *p, uint8_t n) {
  if (n < 3) return sendError(2);
  uint8_t expect = p[0];
  uint32_t timeoutUs = (uint32_t)p[1] * 1000;
  uint32_t t0 = micros();
  busSendRaw(p + 2, n - 2);
  uint32_t deadline = micros() + timeoutUs;
  uint8_t out[255];
  uint8_t status = skipEcho(deadline) ? 0 : 1;
  size_t got = 0;
  while (status == 0 && got < expect && got < sizeof out - 5) {
    int b = readByte(deadline);
    if (b < 0) { status = 1; break; }
    out[5 + got++] = b;
  }
  uint32_t t = micros() - t0;
  out[0] = status;
  put32(out + 1, t);
  sendFrame(0x81, out, 5 + got);
}

static void cmdCycle(const uint8_t *p, uint8_t n) {
  if (n < 2) return sendError(2);
  uint8_t flags = p[0], cnt = p[1];
  if (cnt == 0 || cnt > MAX_IDS || n < 2 + cnt + ((flags & 1) ? 2 * cnt : 0)) return sendError(3);
  const uint8_t *ids = p + 2;
  const uint8_t *goals = p + 2 + cnt;

  uint32_t tWrite = 0, tRead = 0;
  if (flags & 1) {
    uint8_t par[2 + MAX_IDS * 3];
    size_t k = 0;
    par[k++] = REG_GOAL_POS;
    par[k++] = 2;
    for (uint8_t i = 0; i < cnt; i++) {
      par[k++] = ids[i];
      par[k++] = goals[2 * i];
      par[k++] = goals[2 * i + 1];
    }
    uint32_t t0 = micros();
    busSend(BROADCAST, INST_SYNC_WRITE, par, k);
    skipEcho(micros() + 1000);  // keep the echo out of the next read
    tWrite = micros() - t0;
  }

  uint8_t out[9 + MAX_IDS * 5] = {0};
  uint8_t nOk = 0;
  if (flags & 2) {
    uint32_t t0 = micros();
    if (flags & 4) {  // one SYNC READ, the servos answer one after another
      uint8_t par[2 + MAX_IDS];
      par[0] = REG_PRESENT_POS;
      par[1] = 4;
      memcpy(par + 2, ids, cnt);
      busSend(BROADCAST, INST_SYNC_READ, par, 2 + cnt);
      uint32_t deadline = micros() + READ_TIMEOUT_US + 300 * cnt;
      if (skipEcho(deadline)) {
        for (uint8_t r = 0; r < cnt; r++) {
          uint8_t rid, d[4];
          if (readStatus(&rid, d, 4, deadline) != 4) break;
          for (uint8_t i = 0; i < cnt; i++) {
            if (ids[i] != rid || out[9 + 5 * i]) continue;
            out[9 + 5 * i] = 1;
            memcpy(out + 10 + 5 * i, d, 4);
            nOk++;
          }
        }
      }
    } else {  // n single READs
      for (uint8_t i = 0; i < cnt; i++) {
        uint8_t par[2] = {REG_PRESENT_POS, 4};
        busSend(ids[i], INST_READ, par, 2);
        uint32_t deadline = micros() + READ_TIMEOUT_US;
        uint8_t rid, d[4];
        if (skipEcho(deadline) && readStatus(&rid, d, 4, deadline) == 4 && rid == ids[i]) {
          out[9 + 5 * i] = 1;
          memcpy(out + 10 + 5 * i, d, 4);
          nOk++;
        }
      }
    }
    tRead = micros() - t0;
  }
  put32(out, tWrite);
  put32(out + 4, tRead);
  out[8] = nOk;
  sendFrame(0x82, out, 9 + 5 * cnt);
}

// ===== I2C (IMU) =====
static void cmdI2cWrite(const uint8_t *p, uint8_t n) {
  if (n < 2) return sendError(2);
  Wire.beginTransmission(p[0]);
  Wire.write(p + 1, n - 1);  // register, then data
  uint8_t st = Wire.endTransmission();
  sendFrame(0x85, &st, 1);
}

static void cmdI2cRead(const uint8_t *p, uint8_t n) {
  if (n < 3 || p[2] == 0 || p[2] > 64) return sendError(2);
  uint8_t out[65] = {0};
  Wire.beginTransmission(p[0]);
  Wire.write(p[1]);
  if (Wire.endTransmission(false) != 0) {
    out[0] = 1;
    return sendFrame(0x86, out, 1);
  }
  uint8_t got = Wire.requestFrom(p[0], p[2]);
  for (uint8_t i = 0; i < got && Wire.available(); i++) out[1 + i] = Wire.read();
  out[0] = (got == p[2]) ? 0 : 2;
  sendFrame(0x86, out, 1 + p[2]);
}

static void detectEcho() {
  // READ to an unused ID: if the exact bytes come straight back, the line echoes our TX
  uint8_t par[2] = {REG_PRESENT_POS, 2};
  busSend(253, INST_READ, par, 2);
  uint8_t rx[16];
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

// ===== USB frame parser =====
static uint8_t rxBuf[260];
static size_t rxLen = 0;

static void handleFrame(uint8_t cmd, const uint8_t *p, uint8_t n) {
  switch (cmd) {
    case 0x01: cmdRaw(p, n); break;
    case 0x02: cmdCycle(p, n); break;
    case 0x03: sendFrame(0x83, p, n); break;
    case 0x04: {
      uint8_t out[5];
      out[0] = busEcho;
      put32(out + 1, BAUD);
      sendFrame(0x84, out, 5);
      break;
    }
    case 0x05: cmdI2cWrite(p, n); break;
    case 0x06: cmdI2cRead(p, n); break;
    default: sendError(1);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.ignoreFlowControl();
  Bus.setTX(SERVO_TX_PIN);
  Bus.setRX(SERVO_RX_PIN);
  Bus.setFIFOSize(256);
  Bus.begin(BAUD);
  Wire.setSDA(I2C_SDA_PIN);
  Wire.setSCL(I2C_SCL_PIN);
  Wire.setClock(I2C_HZ);
  Wire.begin();
  Wire.setTimeout(5, true);
  delay(100);
  detectEcho();
}

void loop() {
  while (Serial.available()) {
    uint8_t b = Serial.read();
    if (rxLen == 0 && b != 0xA5) continue;
    if (rxLen == 1 && b != 0x5A) { rxLen = (b == 0xA5) ? 1 : 0; continue; }
    rxBuf[rxLen++] = b;
    if (rxLen >= 4 && rxLen == (size_t)rxBuf[3] + 5) {
      uint8_t sum = 0;
      for (size_t k = 2; k < rxLen - 1; k++) sum += rxBuf[k];
      if ((uint8_t)~sum == rxBuf[rxLen - 1]) handleFrame(rxBuf[2], rxBuf + 4, rxBuf[3]);
      else sendError(0);
      rxLen = 0;
    }
  }
}
