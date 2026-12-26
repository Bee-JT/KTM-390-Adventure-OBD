// KTM 390 Adventure v2 BLE Tool: 20 Hz Listen-Only Ride Dash + Full Workshop
// Hardware: ESP32 + MCP2515 (8 MHz, TJA1050), SCK=18, SO=19 (1k/2.2k), SI=23, CS=4
// Arduino IDE: Tools -> Partition Scheme -> Huge APP (3MB No OTA/1MB SPIFFS)
#include <SPI.h>
#include <mcp2515.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#define MCP_CRYSTAL MCP_8MHZ
#define BLE_LED_PIN 2   // Standard ESP32 DevKit blue on-board LED

#define SVC_UUID   "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define TELEM_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define CMD_UUID   "beb5483e-36e1-4688-b7f5-ea07361b26a9"
#define RESP_UUID  "beb5483e-36e1-4688-b7f5-ea07361b26aa"

MCP2515 mcp(4, 2000000);   // CS on D4 (GPIO 4), 2 MHz SPI safe for 1k/2.2k divider

BLECharacteristic *pTelemChar = nullptr;
BLECharacteristic *pRespChar  = nullptr;

volatile bool bleConnected = false;
volatile bool needAdv      = false;
volatile uint32_t discMs   = 0;

char cmdBuf[32];
volatile bool cmdReady = false;

enum CanMode { MODE_RIDE, MODE_TUNING };
CanMode canMode = MODE_RIDE;

// Strictly verified broadcast signals (Listen-Only Ride Mode)
uint16_t rpm = 0;
uint8_t  tpsPct = 0;
uint8_t  gear = 0;
uint8_t  clutch = 0;
uint16_t fBrake = 0;
uint16_t coolantX10 = 0;
uint8_t  engRun = 0;
uint8_t  thState = 0;

uint32_t ovrCount = 0;
uint32_t lastFrameMs = 0;
uint32_t lastPushMs = 0;
uint32_t lastSecMs = 0;
uint32_t lastTuneMs = 0;

class ServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    bleConnected = true;
    needAdv = false;
    digitalWrite(BLE_LED_PIN, HIGH);
  }
  void onDisconnect(BLEServer *s) override {
    bleConnected = false;
    needAdv = true;
    discMs = millis();
    digitalWrite(BLE_LED_PIN, LOW);
  }
};

class CmdCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    auto val = pChar->getValue();   // Works on both Core 2.x (std::string) and 3.x (String)
    if (val.length() > 0 && !cmdReady) {
      size_t n = val.length() < sizeof(cmdBuf) - 1 ? val.length() : sizeof(cmdBuf) - 1;
      memcpy(cmdBuf, val.c_str(), n);
      cmdBuf[n] = '\0';
      cmdReady = true;
    }
  }
};

bool busAlive() {
  return lastFrameMs != 0 && (millis() - lastFrameMs < 3500);
}

// Strict Listen-Only with silicon filters on the 5 verified broadcast IDs (~260 fps)
bool initCanRide() {
  canMode = MODE_RIDE;
  mcp.reset();
  if (mcp.setBitrate(CAN_500KBPS, MCP_CRYSTAL) != MCP2515::ERROR_OK) return false;
  mcp.setFilterMask(MCP2515::MASK0, false, 0x7FF);
  mcp.setFilterMask(MCP2515::MASK1, false, 0x7FF);
  mcp.setFilter(MCP2515::RXF0, false, 0x120);  // RPM + Throttle Grip (50 Hz)
  mcp.setFilter(MCP2515::RXF1, false, 0x129);  // Gear + Clutch (50 Hz)
  mcp.setFilter(MCP2515::RXF2, false, 0x290);  // Front Brake Raw (100 Hz)
  mcp.setFilter(MCP2515::RXF3, false, 0x540);  // Coolant Temp + Eng Run (10 Hz)
  mcp.setFilter(MCP2515::RXF4, false, 0x128);  // Throttle/Key State (50 Hz)
  mcp.setFilter(MCP2515::RXF5, false, 0x540);
  return mcp.setListenOnlyMode() == MCP2515::ERROR_OK;
}

bool initCanOpen() {
  mcp.reset();
  if (mcp.setBitrate(CAN_500KBPS, MCP_CRYSTAL) != MCP2515::ERROR_OK) return false;
  mcp.setFilterMask(MCP2515::MASK0, false, 0x000);
  mcp.setFilterMask(MCP2515::MASK1, false, 0x000);
  return mcp.setListenOnlyMode() == MCP2515::ERROR_OK;
}

bool initCanDiag(uint16_t rxFilter, uint16_t rxMask) {
  mcp.reset();
  if (mcp.setBitrate(CAN_500KBPS, MCP_CRYSTAL) != MCP2515::ERROR_OK) return false;
  mcp.setFilterMask(MCP2515::MASK0, false, rxMask);
  mcp.setFilterMask(MCP2515::MASK1, false, rxMask);
  const MCP2515::RXF f[6] = {MCP2515::RXF0, MCP2515::RXF1, MCP2515::RXF2,
                             MCP2515::RXF3, MCP2515::RXF4, MCP2515::RXF5};
  for (int i = 0; i < 6; i++) mcp.setFilter(f[i], false, rxFilter);
  return mcp.setNormalMode() == MCP2515::ERROR_OK;
}

bool canSend(uint16_t id, const uint8_t *d) {
  can_frame m = {};
  m.can_id = id;
  m.can_dlc = 8;
  memcpy(m.data, d, 8);
  return mcp.sendMessage(&m) == MCP2515::ERROR_OK;
}

// ISO 15765-2 single/multi-frame diagnostic request
int isoTpReq(uint16_t txId, uint16_t rxMin, uint16_t rxMax,
             const uint8_t *req, uint8_t len, uint8_t *out, int maxOut,
             uint16_t timeoutMs = 250) {
  if (len == 0 || len > 7) return -1;
  can_frame m;
  for (int i = 0; i < 32 && mcp.readMessage(&m) == MCP2515::ERROR_OK; i++) {}

  uint8_t tx[8] = {len};
  memcpy(tx + 1, req, len);
  if (!canSend(txId, tx)) return -1;

  int total = 0, got = 0;
  uint8_t seq = 1;
  uint16_t ecu = 0;
  uint32_t t0 = millis();

  while (millis() - t0 < timeoutMs) {
    if (mcp.readMessage(&m) != MCP2515::ERROR_OK) {
      delayMicroseconds(100);
      continue;
    }
    uint16_t id = m.can_id & 0x7FF;
    if (id < rxMin || id > rxMax) continue;
    if (ecu && id != ecu) continue;
    lastFrameMs = millis();

    uint8_t type = m.data[0] >> 4;
    if (type == 0) {
      int n = m.data[0] & 0x0F;
      if (n < 1 || n > 7) continue;
      if (n >= 3 && m.data[1] == 0x7F && m.data[3] == 0x78) { t0 = millis(); continue; }
      if (n > maxOut) n = maxOut;
      memcpy(out, m.data + 1, n);
      return n;
    }
    if (type == 1 && !ecu) {
      ecu = id;
      total = ((m.data[0] & 0x0F) << 8) | m.data[1];
      if (total < 8 || total > maxOut) return -1;
      memcpy(out, m.data + 2, 6);
      got = 6;
      uint8_t fc[8] = {0x30, 0x00, 0x00, 0, 0, 0, 0, 0};
      uint16_t fcId = (txId == 0x7DF) ? (ecu - 8) : txId;
      if (!canSend(fcId, fc)) return -1;
      t0 = millis();
    } else if (type == 2 && ecu) {
      if ((m.data[0] & 0x0F) != (seq & 0x0F)) return -1;
      int n = (total - got > 7) ? 7 : (total - got);
      memcpy(out + got, m.data + 1, n);
      got += n;
      seq++;
      t0 = millis();
      if (got >= total) return got;
    }
  }
  return -1;
}

String fmtHex(const uint8_t *d, int n) {
  String s;
  char b[4];
  for (int i = 0; i < n; i++) {
    snprintf(b, sizeof b, i ? " %02X" : "%02X", d[i]);
    s += b;
  }
  return s;
}

String fmtAsciiSafe(const uint8_t *d, int n) {
  String s;
  bool anyPrint = false;
  for (int i = 0; i < n; i++) {
    char c = (char)d[i];
    if (c >= 0x20 && c <= 0x7E && c != '"' && c != '\\') {
      s += c;
      anyPrint = true;
    } else if (c != 0x00 && c != (char)0xFF) {
      s += '.';
    }
  }
  s.trim();
  return anyPrint ? s : fmtHex(d, n);
}

String fmtDtc2(uint8_t hi, uint8_t lo) {
  char b[8];
  snprintf(b, sizeof b, "%c%X%X%02X", "PCBU"[hi >> 6], (hi >> 4) & 3, hi & 0x0F, lo);
  return String(b);
}

// Send newline-terminated JSON in universal 20-byte chunks (immune to MTU limits)
void sendBleJson(const String &json) {
  if (!bleConnected || !pRespChar) return;
  String msg = json + "\n";
  size_t total = msg.length();
  for (size_t off = 0; off < total && bleConnected; off += 20) {
    size_t n = (total - off > 20) ? 20 : (total - off);
    pRespChar->setValue((uint8_t *)(msg.c_str() + off), n);
    pRespChar->notify();
    delay(12);
  }
}

void drainCan() {
  if (canMode != MODE_RIDE) return;
  can_frame m;
  for (int n = 0; n < 24 && mcp.readMessage(&m) == MCP2515::ERROR_OK; n++) {
    uint16_t id = m.can_id & 0x7FF;
    lastFrameMs = millis();
    if (id == 0x120 && m.can_dlc >= 3) {
      rpm = ((uint16_t)m.data[0] << 8) | m.data[1];
      uint16_t pct = ((uint16_t)m.data[2] * 100 + 127) / 254;
      tpsPct = pct > 100 ? 100 : pct;
    } else if (id == 0x129 && m.can_dlc >= 1) {
      gear = (m.data[0] >> 4) & 0x0F;
      clutch = (m.data[0] & 0x08) ? 1 : 0;
    } else if (id == 0x290 && m.can_dlc >= 2) {
      fBrake = ((uint16_t)m.data[0] << 4) | (m.data[1] >> 4);
    } else if (id == 0x540 && m.can_dlc >= 7) {
      engRun = (m.data[2] & 0x40) ? 0 : 1;
      coolantX10 = ((uint16_t)m.data[5] << 8) | m.data[6];
    } else if (id == 0x128 && m.can_dlc >= 3) {
      thState = m.data[2];
    }
  }
}

// 18-byte binary packet pushed at 20 Hz (fits inside a single BLE frame)
void pushTelemetry() {
  if (!bleConnected || canMode != MODE_RIDE || !pTelemChar) return;
  uint32_t age = lastFrameMs ? (millis() - lastFrameMs) : 99999;
  uint8_t pkt[18];
  pkt[0] = rpm & 0xFF;        pkt[1] = rpm >> 8;
  pkt[2] = tpsPct;
  pkt[3] = gear;
  pkt[4] = (clutch ? 1 : 0) | (engRun ? 2 : 0) | (busAlive() ? 4 : 0);
  pkt[5] = thState;
  pkt[6] = fBrake & 0xFF;     pkt[7] = fBrake >> 8;
  pkt[8] = coolantX10 & 0xFF; pkt[9] = coolantX10 >> 8;
  memcpy(pkt + 10, &ovrCount, 4);
  memcpy(pkt + 14, &age, 4);
  pTelemChar->setValue(pkt, sizeof(pkt));
  pTelemChar->notify();
}

// ---- Workshop Command Handlers ----
String runObd() {
  if (!busAlive()) return "{\"ok\":0,\"err\":\"Bus silent - turn ignition and kill switch ON\"}";
  if (!initCanDiag(0x7E8, 0x7FF)) {
    initCanRide();
    return "{\"ok\":0,\"err\":\"MCP2515 mode switch failed\"}";
  }

  uint8_t r[32], req0[2] = {0x01, 0x00};
  int n0 = isoTpReq(0x7DF, 0x7E8, 0x7E8, req0, 2, r, sizeof r, 250);
  if (n0 < 6 || r[0] != 0x41) {
    initCanRide();
    return "{\"ok\":0,\"err\":\"No Mode 01 reply on 0x7DF->0x7E8 (check kill switch ON)\"}";
  }

  uint32_t masks[6] = {0, 0, 0, 0, 0, 0};
  String supList = "";
  int maxBlocks = 0;
  for (int k = 0; k < 6; k++) {
    if (k > 0) {
      uint8_t rk[2] = {0x01, (uint8_t)(k * 0x20)};
      int nk = isoTpReq(0x7DF, 0x7E8, 0x7E8, rk, 2, r, sizeof r, 220);
      if (nk < 6 || r[0] != 0x41) break;
    }
    masks[k] = ((uint32_t)r[2] << 24) | ((uint32_t)r[3] << 16) | ((uint32_t)r[4] << 8) | r[5];
    maxBlocks = k + 1;
    for (int i = 1; i <= 32; i++) {
      if (masks[k] & (1UL << (32 - i))) {
        char hx[4]; snprintf(hx, sizeof hx, "%02X ", k * 0x20 + i);
        supList += hx;
      }
    }
    if (!(masks[k] & 1)) break;
  }
  supList.trim();

  String vals = "";
  for (int k = 0; k < maxBlocks; k++) {
    for (int i = 1; i <= 31; i++) {
      if (!(masks[k] & (1UL << (32 - i)))) continue;
      uint8_t p = k * 0x20 + i;
      uint8_t rq[2] = {0x01, p};
      int nr = isoTpReq(0x7DF, 0x7E8, 0x7E8, rq, 2, r, sizeof r, 180);
      if (nr < 3 || r[0] != 0x41 || r[1] != p) continue;
      if (vals.length()) vals += ",";
      vals += "\"" + String(p) + "\":\"" + fmtHex(r + 2, nr - 2) + "\"";
    }
  }

  initCanRide();
  return String("{\"ok\":1,\"ecu\":\"0x7DF->0x7E8\",\"bcastCool\":") + String(coolantX10) +
         ",\"sup\":\"" + supList + "\",\"v\":{" + vals + "}}";
}

String readObdDtcList(uint8_t mode) {
  uint8_t r[128];
  int n = isoTpReq(0x7DF, 0x7E8, 0x7E8, &mode, 1, r, sizeof r, 350);
  if (n < 0) return "\"no reply\"";
  if (n >= 3 && r[0] == 0x7F) {
    char e[24]; snprintf(e, sizeof e, "\"NRC 0x%02X\"", r[2]); return String(e);
  }
  if (n < 2 || r[0] != mode + 0x40) return "\"raw: " + fmtHex(r, n) + "\"";
  int cnt = r[1];
  if (cnt == 0) return "[]";
  String arr = "[";
  for (int i = 2; i + 1 < n && i < 2 + 2 * cnt; i += 2) {
    if (r[i] == 0 && r[i + 1] == 0) continue;
    if (arr.length() > 1) arr += ",";
    arr += "\"" + fmtDtc2(r[i], r[i + 1]) + "\"";
  }
  arr += "]";
  return arr;
}

String decodeUds19(const uint8_t *r, int n, uint8_t subfn) {
  if (n < 0) return "no reply";
  if (n >= 3 && r[0] == 0x7F) {
    char nb[20]; snprintf(nb, sizeof nb, "NRC 0x%02X", r[2]); return String(nb);
  }
  if (r[0] != 0x59 || n < 2) return "raw: " + fmtHex(r, n);
  if (subfn == 0x01 && n >= 6) {
    uint16_t cnt = ((uint16_t)r[4] << 8) | r[5];
    char cb[40]; snprintf(cb, sizeof cb, "count=%u (avail:0x%02X fmt:0x%02X)", cnt, r[2], r[3]);
    return String(cb);
  }
  if (n < 3) return "raw: " + fmtHex(r, n);
  String list = "";
  for (int i = 3; i + 3 < n; i += 4) {
    if (list.length()) list += ", ";
    char tb[24];
    snprintf(tb, sizeof tb, "%s-%02X[st:%02X]",
             fmtDtc2(r[i], r[i + 1]).c_str(), r[i + 2], r[i + 3]);
    list += tb;
  }
  if (!list.length()) {
    char eb[28]; snprintf(eb, sizeof eb, "none (avail:0x%02X)", r[2]); return String(eb);
  }
  return list;
}

String runDtc() {
  if (!busAlive()) return "{\"ok\":0,\"err\":\"Bus silent - turn ignition and kill switch ON\"}";
  if (!initCanDiag(0x7E8, 0x7FF)) {
    initCanRide();
    return "{\"ok\":0,\"err\":\"MCP2515 mode switch failed\"}";
  }

  String stored  = readObdDtcList(0x03);
  String pending = readObdDtcList(0x07);
  String perm    = readObdDtcList(0x0A);

  uint8_t r[160];
  String ff = "\"none\"";
  uint8_t ffReq[3] = {0x02, 0x02, 0x00};
  int nff = isoTpReq(0x7DF, 0x7E8, 0x7E8, ffReq, 3, r, sizeof r, 220);
  if (nff >= 5 && r[0] == 0x42 && r[1] == 0x02 && (r[3] != 0 || r[4] != 0)) {
    ff = "\"DTC " + fmtDtc2(r[3], r[4]);
    uint8_t fRpm[3] = {0x02, 0x0C, 0x00};
    if (isoTpReq(0x7DF, 0x7E8, 0x7E8, fRpm, 3, r, sizeof r, 150) >= 5 && r[0] == 0x42)
      ff += " | RPM " + String((((uint16_t)r[3] << 8) | r[4]) / 4);
    uint8_t fClt[3] = {0x02, 0x05, 0x00};
    if (isoTpReq(0x7DF, 0x7E8, 0x7E8, fClt, 3, r, sizeof r, 150) >= 4 && r[0] == 0x42)
      ff += " | Coolant " + String((int)r[3] - 40) + "C";
    ff += "\"";
  }

  struct Target { uint16_t tx; uint16_t rx; const char *name; };
  const Target targets[] = {
    {0x7E0, 0x7E8, "Engine (0x7E0)"},
    {0x7E1, 0x7E9, "ABS (0x7E1)"}
  };

  String uds = "[";
  for (int t = 0; t < 2; t++) {
    const Target &tg = targets[t];
    if (!initCanDiag(tg.rx, 0x7FF)) continue;

    uint8_t extReq[2] = {0x10, 0x03};
    int ne = isoTpReq(tg.tx, tg.rx, tg.rx, extReq, 2, r, sizeof r, 250);
    String sess = (ne >= 2 && r[0] == 0x50) ? "ExtOK"
                : (ne >= 3 && r[0] == 0x7F) ? ("ExtNRC 0x" + fmtHex(r + 2, 1))
                : "DefaultOnly";

    uint8_t q02ff[3] = {0x19, 0x02, 0xFF};
    int n1 = isoTpReq(tg.tx, tg.rx, tg.rx, q02ff, 3, r, sizeof r, 250);
    String res = "19 02 FF: " + decodeUds19(r, n1, 0x02);

    if (n1 < 1 || r[0] != 0x59) {
      uint8_t q028f[3] = {0x19, 0x02, 0x8F};
      int n2 = isoTpReq(tg.tx, tg.rx, tg.rx, q028f, 3, r, sizeof r, 250);
      res += " | 19 02 8F: " + decodeUds19(r, n2, 0x02);

      uint8_t q01ff[3] = {0x19, 0x01, 0xFF};
      int n3 = isoTpReq(tg.tx, tg.rx, tg.rx, q01ff, 3, r, sizeof r, 250);
      res += " | 19 01 FF: " + decodeUds19(r, n3, 0x01);

      uint8_t q0a[2] = {0x19, 0x0A};
      int n4 = isoTpReq(tg.tx, tg.rx, tg.rx, q0a, 2, r, sizeof r, 250);
      res += " | 19 0A: " + decodeUds19(r, n4, 0x0A);
    }

    uint8_t defReq[2] = {0x10, 0x01};
    isoTpReq(tg.tx, tg.rx, tg.rx, defReq, 2, r, sizeof r, 100);

    if (uds.length() > 1) uds += ",";
    uds += String("{\"id\":\"") + tg.name + " [" + sess + "]\",\"res\":\"" + res + "\"}";
  }
  uds += "]";

  initCanRide();
  return String("{\"ok\":1,\"stored\":") + stored +
         ",\"pending\":" + pending + ",\"perm\":" + perm +
         ",\"ff\":" + ff + ",\"uds\":" + uds + "}";
}

String runTune() {
  if (!busAlive() && canMode != MODE_TUNING)
    return "{\"ok\":0,\"err\":\"Bus silent - turn ignition and kill switch ON\"}";
  if (canMode != MODE_TUNING) {
    if (!initCanDiag(0x7E8, 0x7FF)) {
      initCanRide();
      return "{\"ok\":0,\"err\":\"MCP2515 mode switch failed\"}";
    }
    canMode = MODE_TUNING;
  }
  lastTuneMs = millis();

  const uint8_t tunePids[] = {0x03, 0x04, 0x05, 0x06, 0x07, 0x0B, 0x0C, 0x0E, 0x0F, 0x14, 0x42};
  uint8_t r[16];
  String vals = "";
  for (uint8_t p : tunePids) {
    uint8_t rq[2] = {0x01, p};
    int nr = isoTpReq(0x7DF, 0x7E8, 0x7E8, rq, 2, r, sizeof r, 120);
    if (nr < 3 || r[0] != 0x41 || r[1] != p) continue;
    if (vals.length()) vals += ",";
    vals += "\"" + String(p) + "\":\"" + fmtHex(r + 2, nr - 2) + "\"";
  }
  if (!vals.length()) {
    initCanRide();
    return "{\"ok\":0,\"err\":\"No ECU reply (check kill switch ON)\"}";
  }
  return "{\"ok\":1,\"v\":{" + vals + "}}";
}

String runClear() {
  if (!busAlive()) return "{\"ok\":0,\"err\":\"Bus silent - turn ignition and kill switch ON\"}";
  if (!initCanDiag(0x7E8, 0x7FF)) {
    initCanRide();
    return "{\"ok\":0,\"err\":\"MCP2515 mode switch failed\"}";
  }

  uint8_t r[64], rpmReq[2] = {0x01, 0x0C};
  int nr = isoTpReq(0x7DF, 0x7E8, 0x7E8, rpmReq, 2, r, sizeof r, 250);
  if (nr < 4 || r[0] != 0x41 || r[1] != 0x0C) {
    initCanRide();
    return "{\"ok\":0,\"err\":\"Cannot verify engine is OFF (no RPM reply)\"}";
  }
  uint16_t obdRpm = (((uint16_t)r[2] << 8) | r[3]) / 4;
  if (obdRpm > 0) {
    initCanRide();
    return "{\"ok\":0,\"err\":\"Refused: switch engine OFF (keep ignition + kill switch ON)\"}";
  }

  uint8_t clrReq = 0x04;
  int nc = isoTpReq(0x7DF, 0x7E8, 0x7E8, &clrReq, 1, r, sizeof r, 500);
  String status;
  bool ok = false;
  if (nc >= 1 && r[0] == 0x44) { ok = true; status = "Mode 0x04 accepted (0x44)"; }
  else if (nc >= 3 && r[0] == 0x7F) status = "ECU refused: NRC 0x" + fmtHex(r + 2, 1);
  else if (nc < 0) status = "No reply to Mode 0x04";
  else status = "Unexpected reply: " + fmtHex(r, nc);

  delay(300);
  String postStored = readObdDtcList(0x03);
  String postPending = readObdDtcList(0x07);
  initCanRide();

  return String("{\"ok\":") + (ok ? "1" : "0") + ",\"msg\":\"" + status +
         "\",\"stored\":" + postStored + ",\"pending\":" + postPending + "}";
}

String runDiscover() {
  if (!busAlive()) return "{\"ok\":0,\"err\":\"Bus silent - turn ignition and kill switch ON\"}";

  uint8_t r[96];
  String obdVin = "not supported";
  if (initCanDiag(0x7E8, 0x7FF)) {
    uint8_t vReq[2] = {0x09, 0x02};
    int nv = isoTpReq(0x7DF, 0x7E8, 0x7E8, vReq, 2, r, sizeof r, 300);
    if (nv > 3 && r[0] == 0x49) obdVin = fmtAsciiSafe(r + 3, nv - 3);
  }

  struct Pair { uint16_t tx; uint16_t rx; };
  const Pair pairs[] = {
    {0x7E0,0x7E8},{0x7E1,0x7E9},{0x7E2,0x7EA},{0x7E3,0x7EB},
    {0x7E4,0x7EC},{0x7E5,0x7ED},{0x7E6,0x7EE},{0x7E7,0x7EF},
    {0x710,0x718},{0x720,0x728},{0x740,0x748},{0x760,0x768}
  };
  const uint16_t dids[] = {0xF190, 0xF187, 0xF189, 0xF191, 0xF18A, 0xF194};
  const char *dNames[] = {"VIN", "Part", "SW", "HW", "Supplier", "SWNum"};

  String mods = "[";
  for (const Pair &p : pairs) {
    if (!initCanDiag(p.rx, 0x7FF)) continue;
    uint8_t tp[2] = {0x3E, 0x00};
    int nt = isoTpReq(p.tx, p.rx, p.rx, tp, 2, r, sizeof r, 80);
    if (nt <= 0) continue;

    String info = (r[0] == 0x7E) ? "UDS OK" : ("Reply: " + fmtHex(r, nt));
    for (int d = 0; d < 6; d++) {
      uint8_t dr[3] = {0x22, (uint8_t)(dids[d] >> 8), (uint8_t)(dids[d] & 0xFF)};
      int nd = isoTpReq(p.tx, p.rx, p.rx, dr, 3, r, sizeof r, 160);
      if (nd > 3 && r[0] == 0x62 && r[1] == dr[1] && r[2] == dr[2])
        info += String(" | ") + dNames[d] + ": " + fmtAsciiSafe(r + 3, nd - 3);
    }
    if (mods.length() > 1) mods += ",";
    char ab[16]; snprintf(ab, sizeof ab, "0x%03X/0x%03X", p.tx, p.rx);
    mods += String("{\"addr\":\"") + ab + "\",\"info\":\"" + info + "\"}";
  }
  mods += "]";

  initCanRide();
  return String("{\"ok\":1,\"vin\":\"") + obdVin + "\",\"mods\":" + mods + "}";
}

String runSnap() {
  if (!initCanOpen()) {
    initCanRide();
    return "{\"ok\":0,\"err\":\"MCP2515 open-listen failed\"}";
  }
  struct Snap { uint16_t id; uint8_t dlc; uint8_t data[8]; uint16_t cnt; };
  static Snap snaps[48];
  int sc = 0;
  can_frame m;
  uint32_t t0 = millis();
  while (millis() - t0 < 1500) {
    if (mcp.readMessage(&m) == MCP2515::ERROR_OK) {
      uint16_t id = m.can_id & 0x7FF;
      uint8_t dlc = m.can_dlc > 8 ? 8 : m.can_dlc;
      int idx = -1;
      for (int i = 0; i < sc; i++) if (snaps[i].id == id) { idx = i; break; }
      if (idx < 0 && sc < 48) { idx = sc++; snaps[idx].id = id; snaps[idx].cnt = 0; }
      if (idx >= 0) {
        snaps[idx].dlc = dlc;
        memcpy(snaps[idx].data, m.data, dlc);
        snaps[idx].cnt++;
      }
      lastFrameMs = millis();
    } else delayMicroseconds(50);
  }
  initCanRide();

  for (int i = 0; i < sc; i++) {
    for (int j = i + 1; j < sc; j++) {
      if (snaps[j].id < snaps[i].id) { Snap tmp = snaps[i]; snaps[i] = snaps[j]; snaps[j] = tmp; }
    }
  }
  String arr = "[";
  for (int i = 0; i < sc; i++) {
    if (i) arr += ",";
    char hx[20]; int p = 0;
    for (int b = 0; b < snaps[i].dlc; b++) p += snprintf(hx + p, sizeof hx - p, "%02X", snaps[i].data[b]);
    hx[p] = 0;
    char ib[6]; snprintf(ib, sizeof ib, "%03X", snaps[i].id);
    uint16_t hz = (uint16_t)((snaps[i].cnt * 1000UL) / 1500UL);
    arr += String("{\"id\":\"") + ib + "\",\"hz\":" + String(hz) + ",\"hex\":\"" + hx + "\"}";
  }
  arr += "]";
  return "{\"ok\":1,\"ids\":" + arr + "}";
}

void handleCommand(const String &cmd) {
  if (cmd == "ride") {
    if (canMode != MODE_RIDE) initCanRide();
    sendBleJson("{\"ok\":1}");
  } else if (cmd == "obd")       sendBleJson(runObd());
  else if (cmd == "dtc")         sendBleJson(runDtc());
  else if (cmd == "tune")        sendBleJson(runTune());
  else if (cmd == "disc")        sendBleJson(runDiscover());
  else if (cmd == "snap")        sendBleJson(runSnap());
  else if (cmd == "clear:YES")   sendBleJson(runClear());
  else                           sendBleJson("{\"ok\":0,\"err\":\"Unknown command\"}");
}

void setup() {
  Serial.begin(115200);
  pinMode(BLE_LED_PIN, OUTPUT);
  digitalWrite(BLE_LED_PIN, LOW);
  SPI.begin(18, 19, 23);

  if (initCanRide()) Serial.println("MCP2515 Filtered Listen-Only ready.");
  else Serial.println("MCP2515 init failed: check SPI wiring.");

  BLEDevice::init("KTM390-OBD");
  BLEDevice::setMTU(517);

  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCB());

  BLEService *pService = pServer->createService(SVC_UUID);

  pTelemChar = pService->createCharacteristic(
    TELEM_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pTelemChar->addDescriptor(new BLE2902());

  BLECharacteristic *pCmdChar = pService->createCharacteristic(
    CMD_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pCmdChar->setCallbacks(new CmdCB());

  pRespChar = pService->createCharacteristic(
    RESP_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pRespChar->addDescriptor(new BLE2902());

  pService->start();

  BLEAdvertising *pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SVC_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);   // Helps fast 20 Hz connection interval
  BLEDevice::startAdvertising();
  Serial.println("BLE advertising as KTM390-OBD.");
}

void loop() {
  drainCan();

  if (cmdReady) {
    String cmd = String(cmdBuf);
    cmdReady = false;
    handleCommand(cmd);
  }

  uint32_t now = millis();
  if (needAdv && (now - discMs > 500)) {
    needAdv = false;
    if (canMode != MODE_RIDE) initCanRide();
    BLEDevice::startAdvertising();
  }

  // Watchdog: return to strict Listen-Only if Live Tuning stops for 3 s
  if (canMode == MODE_TUNING && (now - lastTuneMs > 3000)) {
    initCanRide();
  }

  if (now - lastSecMs >= 1000) {
    lastSecMs = now;
    uint8_t ef = mcp.getErrorFlags();
    if (ef & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) {
      ovrCount++;
      mcp.clearRXnOVR();
    }
  }

  if (now - lastPushMs >= 50) {   // 20 Hz BLE binary telemetry
    lastPushMs = now;
    pushTelemetry();
  }
}
