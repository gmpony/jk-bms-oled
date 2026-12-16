// JK-BMS (JK-B1A8S20P) BLE monitor for ESP32-C3 SuperMini + OLED.
// Read-only: only sends 0x96 (cell info stream) and 0x97 (device info).
// No settings/MOSFET/control commands are ever sent.

#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include "BLEDevice.h"

// ---------------------------------------------------------------------------
// OLED: ESP32-C3 SuperMini OLED (0.42" 72x40, SSD1306, I2C addr 0x3C)
// ---------------------------------------------------------------------------
#ifndef OLED_SDA
#define OLED_SDA 5
#endif
#ifndef OLED_SCL
#define OLED_SCL 6
#endif

#if defined(OLED_128X64)
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#else
U8G2_SSD1306_72X40_ER_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#endif

// ---------------------------------------------------------------------------
// JK-BMS BLE protocol
// ---------------------------------------------------------------------------
static const char *SERVICE_UUID_STR = "0000ffe0-0000-1000-8000-00805f9b34fb";
static const char *CHAR_UUID_STR = "0000ffe1-0000-1000-8000-00805f9b34fb";

static const uint8_t CMD_CELL_INFO = 0x96;
static const uint8_t CMD_DEVICE_INFO = 0x97;

static const size_t FRAME_SIZE = 300;
static const size_t COMMAND_SIZE = 20;
static const uint8_t FRAME_PREAMBLE[4] = {0x55, 0xAA, 0xEB, 0x90};

static BLEUUID serviceUuid(SERVICE_UUID_STR);
static BLEUUID charUuid(CHAR_UUID_STR);

// ---------------------------------------------------------------------------
// Shared state (written from BLE callback task, read from loop task)
// ---------------------------------------------------------------------------
static volatile bool bleConnected = false;
static volatile bool bleReady = false;
static volatile bool deviceInfoSeen = false;
static volatile int effectiveProtocol = 32;  // 32 = JK02_32S, 24 = JK02_24S

static volatile int g_soc = -1;
static volatile int g_soh = -1;
static volatile uint32_t g_totalMv = 0;
static volatile int32_t g_currentMa = 0;
static volatile uint32_t g_remMah = 0;
static volatile uint32_t g_nomMah = 0;
static volatile uint32_t g_cellSeq = 0;
static volatile uint32_t g_devSeq = 0;
static volatile uint32_t g_crcErrors = 0;
static volatile uint32_t lastCellAt = 0;
static volatile uint32_t lastDeviceAt = 0;

static char g_model[24] = "";
static char g_hw[16] = "";
static char g_sw[16] = "";
static char g_devName[24] = "";

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------
static inline uint16_t rdU16(const uint8_t *d, int i) {
  return (uint16_t)d[i] | ((uint16_t)d[i + 1] << 8);
}
static inline int16_t rdS16(const uint8_t *d, int i) {
  return (int16_t)rdU16(d, i);
}
static inline uint32_t rdU32(const uint8_t *d, int i) {
  return (uint32_t)d[i] | ((uint32_t)d[i + 1] << 8) |
         ((uint32_t)d[i + 2] << 16) | ((uint32_t)d[i + 3] << 24);
}
static inline int32_t rdS32(const uint8_t *d, int i) {
  return (int32_t)rdU32(d, i);
}

static void copyAscii(char *dst, size_t dstSize, const uint8_t *src,
                      size_t maxLen) {
  size_t n = 0;
  while (n < maxLen && n + 1 < dstSize && src[n] != 0) {
    char c = (char)src[n];
    dst[n] = (c >= 32 && c < 127) ? c : ' ';
    n++;
  }
  while (n > 0 && dst[n - 1] == ' ') n--;
  dst[n] = 0;
}

static bool isValidFrame(const uint8_t *f) {
  if (memcmp(f, FRAME_PREAMBLE, 4) != 0) return false;
  uint8_t sum = 0;
  for (size_t i = 0; i < FRAME_SIZE - 1; i++) sum += f[i];
  return sum == f[FRAME_SIZE - 1];
}

static int protocolFromSoftware(const char *sw) {
  int value = 0, digits = 0;
  for (const char *p = sw; *p; p++) {
    if (*p >= '0' && *p <= '9') {
      value = value * 10 + (*p - '0');
      if (++digits > 4) break;
    } else {
      break;
    }
  }
  if (digits == 0) return 0;
  return value >= 11 ? 32 : 24;
}

static void processDeviceInfo(const uint8_t *f) {
  copyAscii(g_model, sizeof(g_model), f + 6, 16);
  copyAscii(g_hw, sizeof(g_hw), f + 22, 8);
  copyAscii(g_sw, sizeof(g_sw), f + 30, 8);
  copyAscii(g_devName, sizeof(g_devName), f + 46, 16);
  int suggested = protocolFromSoftware(g_sw);
  if (suggested != 0) effectiveProtocol = suggested;
  deviceInfoSeen = true;
  lastDeviceAt = millis();
  g_devSeq = g_devSeq + 1;
}

static void processCellInfo(const uint8_t *f) {
  const bool is32 = effectiveProtocol != 24;
  const int off = is32 ? 32 : 0;

  int soc = f[141 + off];
  if (soc > 100) soc = 100;
  g_soc = soc;
  g_soh = f[158 + off];
  g_totalMv = rdU32(f, 118 + off);
  g_currentMa = rdS32(f, 126 + off);
  g_remMah = rdU32(f, 142 + off);
  g_nomMah = rdU32(f, 146 + off);
  lastCellAt = millis();
  g_cellSeq = g_cellSeq + 1;
}

// Reassembles 300-byte frames from fragmented / noisy BLE notifications.
struct FrameAssembler {
  uint8_t buf[1024];
  size_t len = 0;

  void reset() { len = 0; }

  static int findPreamble(const uint8_t *b, size_t n) {
    if (n < 4) return -1;
    for (size_t i = 0; i + 4 <= n; i++) {
      if (b[i] == FRAME_PREAMBLE[0] && b[i + 1] == FRAME_PREAMBLE[1] &&
          b[i + 2] == FRAME_PREAMBLE[2] && b[i + 3] == FRAME_PREAMBLE[3]) {
        return (int)i;
      }
    }
    return -1;
  }

  void feed(const uint8_t *data, size_t n) {
    if (data == NULL || n == 0) return;
    if (n > sizeof(buf)) {
      data += n - sizeof(buf);
      n = sizeof(buf);
      len = 0;
    }
    if (len + n > sizeof(buf)) {
      // Экстренное освобождение места: ищем преамбулу в хвосте.
      int p = findPreamble(buf, len);
      if (p >= 0 && p > 0) {
        memmove(buf, buf + p, len - p);
        len -= p;
      } else {
        len = 0;
      }
    }
    if (len + n > sizeof(buf)) n = sizeof(buf) - len;
    memcpy(buf + len, data, n);
    len += n;

    while (true) {
      int p = findPreamble(buf, len);
      if (p < 0) {
        // Оставить возможное начало преамбулы (до 3 байт).
        size_t keep = 0;
        for (size_t k = 3; k >= 1; k--) {
          if (len >= k && memcmp(buf + len - k, FRAME_PREAMBLE, k) == 0) {
            keep = k;
            break;
          }
        }
        if (keep > 0) memmove(buf, buf + len - keep, keep);
        len = keep;
        break;
      }
      if (p > 0) {
        memmove(buf, buf + p, len - p);
        len -= p;
      }
      if (len < FRAME_SIZE) break;

      if (isValidFrame(buf)) {
        uint8_t type = buf[4];
        if (type == 0x02) {
          processCellInfo(buf);
        } else if (type == 0x03) {
          processDeviceInfo(buf);
        }
        memmove(buf, buf + FRAME_SIZE, len - FRAME_SIZE);
        len -= FRAME_SIZE;
      } else {
        g_crcErrors = g_crcErrors + 1;
        memmove(buf, buf + 1, len - 1);
        len -= 1;
      }
    }
  }
};

static FrameAssembler assembler;

// ---------------------------------------------------------------------------
// BLE client
// ---------------------------------------------------------------------------
static BLEClient *bleClient = nullptr;
static BLERemoteCharacteristic *writeChar = nullptr;
static BLEAdvertisedDevice *targetDevice = nullptr;

static uint32_t lastReq96At = 0;
static uint32_t lastReq97At = 0;

static void notifyCallback(BLERemoteCharacteristic *ch, uint8_t *data,
                           size_t length, bool isNotify) {
  (void)ch;
  (void)isNotify;
  assembler.feed(data, length);
}

class ClientCallbacks : public BLEClientCallbacks {
  void onConnect(BLEClient *p) override {
    (void)p;
    bleConnected = true;
  }
  void onDisconnect(BLEClient *p) override {
    (void)p;
    bleConnected = false;
    bleReady = false;
  }
};
static ClientCallbacks clientCallbacks;

static bool sendCommand(uint8_t command) {
  if (!bleReady || writeChar == nullptr) return false;
  uint8_t frame[COMMAND_SIZE];
  memset(frame, 0, sizeof(frame));
  frame[0] = 0xAA;
  frame[1] = 0x55;
  frame[2] = 0x90;
  frame[3] = 0xEB;
  frame[4] = command;
  frame[5] = 0;
  uint8_t sum = 0;
  for (size_t i = 0; i < COMMAND_SIZE - 1; i++) sum += frame[i];
  frame[COMMAND_SIZE - 1] = sum;

  if (command == CMD_CELL_INFO) lastReq96At = millis();
  if (command == CMD_DEVICE_INFO) lastReq97At = millis();

  bool response = !writeChar->canWriteNoResponse();
  bool ok = writeChar->writeValue(frame, COMMAND_SIZE, response);
  Serial.printf("[BLE] TX 0x%02X -> %s\n", command, ok ? "ok" : "fail");
  return ok;
}

class ScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    String name = dev.haveName() ? dev.getName() : String("");
    String up = name;
    up.toUpperCase();
    bool jkName = up.indexOf("JK") >= 0;
    bool jkService =
        dev.haveServiceUUID() && dev.isAdvertisingService(serviceUuid);
    if (!jkName && !jkService) return;

    Serial.printf("[SCAN] %s  %s  RSSI=%d\n", name.length() ? name.c_str() : "(no name)",
                  dev.getAddress().toString().c_str(), dev.getRSSI());

    if (targetDevice != nullptr) delete targetDevice;
    targetDevice = new BLEAdvertisedDevice(dev);
    BLEDevice::getScan()->stop();
  }
};
static ScanCallbacks scanCallbacks;

static void cleanupBle() {
  bleReady = false;
  bleConnected = false;
  writeChar = nullptr;
  if (bleClient != nullptr) {
    bleClient->disconnect();
    delete bleClient;
    bleClient = nullptr;
  }
  assembler.reset();
}

static bool connectToJk(BLEAdvertisedDevice *dev) {
  Serial.printf("[BLE] connecting to %s (%s)\n",
                dev->haveName() ? dev->getName().c_str() : "(no name)",
                dev->getAddress().toString().c_str());

  bleClient = BLEDevice::createClient();
  if (bleClient == nullptr) return false;
  bleClient->setClientCallbacks(&clientCallbacks);

  if (!bleClient->connect(dev)) {
    Serial.println("[BLE] connect failed");
    cleanupBle();
    return false;
  }
  bleConnected = true;
  Serial.println("[BLE] link up, requesting MTU 517");
  bleClient->setMTU(517);
  delay(120);

  BLERemoteService *svc = bleClient->getService(serviceUuid);
  if (svc == nullptr) {
    Serial.println("[BLE] service FFE0 not found");
    cleanupBle();
    return false;
  }

  BLERemoteCharacteristic *ch = svc->getCharacteristic(charUuid);
  if (ch == nullptr) {
    Serial.println("[BLE] characteristic FFE1 not found");
    cleanupBle();
    return false;
  }
  if (!ch->canNotify() && !ch->canIndicate()) {
    Serial.println("[BLE] FFE1 cannot notify");
    cleanupBle();
    return false;
  }
  if (!ch->canWrite() && !ch->canWriteNoResponse()) {
    Serial.println("[BLE] FFE1 is not writable");
    cleanupBle();
    return false;
  }

  ch->registerForNotify(notifyCallback, true, true);
  writeChar = ch;

  lastCellAt = 0;
  lastDeviceAt = 0;
  lastReq96At = 0;
  lastReq97At = 0;
  deviceInfoSeen = false;
  effectiveProtocol = 32;
  g_soc = -1;
  g_cellSeq = 0;
  g_devSeq = 0;
  assembler.reset();

  bleReady = true;
  Serial.println("[BLE] ready (notifications enabled)");

  // Read-only requests: device info first, then cell info stream.
  sendCommand(CMD_DEVICE_INFO);
  delay(180);
  sendCommand(CMD_CELL_INFO);
  return true;
}

// ---------------------------------------------------------------------------
// OLED UI
// ---------------------------------------------------------------------------
static void drawCentered(const char *text, int y) {
  int w = (int)u8g2.getUTF8Width(text);
  int x = (u8g2.getDisplayWidth() - w) / 2;
  if (x < 0) x = 0;
  u8g2.drawUTF8(x, y, text);
}

static void drawStatus(const char *line1, const char *line2) {
  int h = u8g2.getDisplayHeight();
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  drawCentered(line1, (h <= 40) ? 15 : 26);
  if (line2 != nullptr) {
    u8g2.setFont(u8g2_font_5x7_tf);
    drawCentered(line2, (h <= 40) ? 32 : 46);
  }
  u8g2.sendBuffer();
}

static void drawCharge() {
  int w = u8g2.getDisplayWidth();
  int h = u8g2.getDisplayHeight();
  int soc = g_soc;
  if (soc < 0) soc = 0;
  if (soc > 100) soc = 100;

  char pct[8];
  snprintf(pct, sizeof(pct), "%d%%", soc);

  uint32_t rem = g_remMah;
  uint32_t nom = g_nomMah;
  char bottom[24];
  if (nom > 0) {
    snprintf(bottom, sizeof(bottom), "%u.%u/%u.%uAh", (unsigned)(rem / 1000),
             (unsigned)((rem % 1000) / 100),
             (unsigned)(nom / 1000), (unsigned)((nom % 1000) / 100));
  } else {
    snprintf(bottom, sizeof(bottom), "%.2fV", g_totalMv / 1000.0);
  }

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_logisoso16_tf);
  int bw = (int)u8g2.getUTF8Width(pct);
  int bx = (w - bw) / 2;
  if (bx < 0) bx = 0;
  int bigBaseline = (h <= 40) ? 20 : 31;
  u8g2.drawUTF8(bx, bigBaseline, pct);

  u8g2.setFont(u8g2_font_5x7_tf);
  drawCentered(bottom, (h <= 40) ? 37 : 57);
  u8g2.sendBuffer();
}

// ---------------------------------------------------------------------------
// Setup / loop
// ---------------------------------------------------------------------------
static char lastStatus1[24] = "";
static char lastStatus2[24] = "";

static void showStatusIfChanged(const char *l1, const char *l2 = nullptr) {
  const char *s2 = l2 ? l2 : "";
  if (strcmp(lastStatus1, l1) == 0 && strcmp(lastStatus2, s2) == 0) return;
  strncpy(lastStatus1, l1, sizeof(lastStatus1) - 1);
  lastStatus1[sizeof(lastStatus1) - 1] = 0;
  strncpy(lastStatus2, s2, sizeof(lastStatus2) - 1);
  lastStatus2[sizeof(lastStatus2) - 1] = 0;
  drawStatus(l1, l2);
}

void setup() {
  Serial.begin(115200);
  delay(150);
  Serial.println();
  Serial.println("JK-BMS BLE monitor (ESP32-C3 + OLED), read-only");

  Wire.begin(OLED_SDA, OLED_SCL);
  u8g2.setBusClock(400000);
  u8g2.begin();
  showStatusIfChanged("JK-BMS", "start...");

  BLEDevice::init("JK-BMS-OLED");
  BLEScan *scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(&scanCallbacks, false);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(80);
  scan->setDuplicateFilter(false);

  showStatusIfChanged("SCAN JK-BMS", "BLE");
}

void loop() {
  static uint32_t lastUi = 0;
  static uint32_t lastPrintSeq = 0;
  static uint32_t lastDevPrintSeq = 0;
  static uint32_t attempt = 0;

  if (!bleReady) {
    // ---- Scan ----
    if (targetDevice != nullptr) {
      delete targetDevice;
      targetDevice = nullptr;
    }
    showStatusIfChanged("SCAN JK-BMS", "BLE");
    Serial.printf("[SCAN] attempt %lu\n", (unsigned long)++attempt);
    BLEScan *scan = BLEDevice::getScan();
    scan->clearResults();
    scan->start(4, false);
    if (targetDevice == nullptr) {
      delay(300);
      return;
    }

    // ---- Connect ----
    showStatusIfChanged("CONNECT...", targetDevice->haveName()
                                           ? targetDevice->getName().c_str()
                                           : "JK-BMS");
    if (!connectToJk(targetDevice)) {
      showStatusIfChanged("RETRY", "connect fail");
      delay(1200);
      return;
    }
    delete targetDevice;
    targetDevice = nullptr;
    lastUi = 0;
    return;
  }

  // ---- Ready ----
  if (!bleConnected) {
    Serial.println("[BLE] disconnected");
    cleanupBle();
    showStatusIfChanged("LINK LOST", "rescan...");
    delay(500);
    return;
  }

  uint32_t now = millis();

  // Device info once, then refresh every 20 s.
  bool need97 = !deviceInfoSeen ||
                (lastDeviceAt != 0 && now - lastDeviceAt > 20000);
  if (need97 && now - lastReq97At > 2000) {
    sendCommand(CMD_DEVICE_INFO);
  }

  // Cell info stream: re-request if nothing arrives for 2.5 s.
  bool need96 = (lastCellAt == 0) || (now - lastCellAt > 2500);
  if (need96 && now - lastReq96At > 1500) {
    sendCommand(CMD_CELL_INFO);
  }

  // Serial log for debug (on new frames).
  if (g_devSeq != lastDevPrintSeq) {
    lastDevPrintSeq = g_devSeq;
    Serial.printf("[BMS] %s HW %s SW %s proto JK02_%dS\n", g_model, g_hw, g_sw,
                  (int)effectiveProtocol);
  }
  if (g_cellSeq != lastPrintSeq) {
    lastPrintSeq = g_cellSeq;
    Serial.printf("[BMS] SOC %d%%  %lu.%03lu/%lu.%03lu Ah  %.2f V  %+.2f A  SOH %d%%  crc=%lu\n",
                  (int)g_soc,
                  (unsigned long)(g_remMah / 1000), (unsigned long)(g_remMah % 1000),
                  (unsigned long)(g_nomMah / 1000), (unsigned long)(g_nomMah % 1000),
                  g_totalMv / 1000.0, g_currentMa / 1000.0, (int)g_soh,
                  (unsigned long)g_crcErrors);
  }

  // OLED refresh.
  if (now - lastUi >= 500) {
    lastUi = now;
    if (lastCellAt == 0 || g_soc < 0) {
      char l2[24];
      if (deviceInfoSeen && g_sw[0] != 0) {
        snprintf(l2, sizeof(l2), "SW %s", g_sw);
      } else {
        snprintf(l2, sizeof(l2), "wait data");
      }
      drawStatus("WAIT DATA", l2);
      strncpy(lastStatus1, "WAIT DATA", sizeof(lastStatus1) - 1);
    } else {
      lastStatus1[0] = 0;
      lastStatus2[0] = 0;
      drawCharge();
    }
  }

  delay(30);
}
