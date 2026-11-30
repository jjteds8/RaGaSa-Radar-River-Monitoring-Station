/*
  HLK-LD2413 (24 GHz FMCW liquid-level radar) test sketch
  ESP32-S3 SuperMini, Arduino core 3.x, no external libraries

  WIRING (the module is 3.3 V ONLY, supply range 3.0-3.6 V):
    LD2413 3V3        -> ESP32 3V3
    LD2413 GND        -> ESP32 GND
    LD2413 OT1 (TX)   -> ESP32 RADAR_RX pin (GPIO18, as in the RAGASA paper)
    LD2413 RX         -> ESP32 RADAR_TX pin (GPIO17, as in the RAGASA paper)
    LD2413 OT2        -> not used
  GPIO4 is left free for your Doppler IF amplifier input.

  PROTOCOL (HLK-LD2413 User Manual V1.0):
    UART 115200, 8N1, little endian
    Report frame : F4 F3 F2 F1 | len(2) | distance (float32, mm) | F8 F7 F6 F5
    Command frame: FD FC FB FA | len(2) | command word(2) + value | 04 03 02 01
    Defaults     : range 250..7500 mm, report period 160 ms
    Range 150..10500 mm, accuracy +/-3 mm, period 50..1000 ms

  Open the Serial Monitor at 115200, newline = "Newline". Type h for the command list.
  Board: ESP32S3 Dev Module, USB CDC On Boot: Enabled.
*/

#include <Arduino.h>

#define RADAR_RX   18   // paper: UART1 on GPIO17/GPIO18 (ESP32-S3 UART1 default: TX=17, RX=18)
#define RADAR_TX   17
#define RADAR_BAUD 115200

static const uint8_t HDR_DATA[4] = {0xF4, 0xF3, 0xF2, 0xF1};
static const uint8_t END_DATA[4] = {0xF8, 0xF7, 0xF6, 0xF5};
static const uint8_t HDR_CMD[4]  = {0xFD, 0xFC, 0xFB, 0xFA};
static const uint8_t END_CMD[4]  = {0x04, 0x03, 0x02, 0x01};

// ---------------- state ----------------
static bool     rawDump   = false;
static bool     quiet     = false;          // suppress distance prints while configuring
static float    sensorHeightMm = 0;         // optional: height of sensor above riverbed/reference
static uint32_t goodFrames = 0, badFrames = 0, lastByteMs = 0, lastStatMs = 0, lastFrames = 0;
static float    hist[5]; static uint8_t histN = 0, histI = 0;
static bool     zeroWarned = false;

// ack capture for commands
static volatile bool ackSeen = false;
static uint16_t ackLen = 0;
static uint8_t  ackBuf[40];

// ---------------- frame parser ----------------
enum { S_HUNT, S_LEN, S_PAY, S_END };
static uint8_t  st = S_HUNT, kind = 0;      // kind 1 = data, 2 = command ack
static uint8_t  sr[4];                      // rolling header window
static uint8_t  lenB[2]; static uint8_t lenN;
static uint16_t plen, pgot;
static uint8_t  pay[40];
static uint8_t  endB[4]; static uint8_t endN;

static bool match4(const uint8_t* a, const uint8_t* b) { return a[0]==b[0]&&a[1]==b[1]&&a[2]==b[2]&&a[3]==b[3]; }

static void onData(float mm) {
  goodFrames++;
  hist[histI] = mm; histI = (histI + 1) % 5; if (histN < 5) histN++;
  if (quiet) return;
  // median of the last few readings (simple, robust against single spikes)
  float t[5]; for (uint8_t i = 0; i < histN; i++) t[i] = hist[i];
  for (uint8_t i = 0; i < histN; i++) for (uint8_t j = i + 1; j < histN; j++) if (t[j] < t[i]) { float x = t[i]; t[i] = t[j]; t[j] = x; }
  float med = t[histN / 2];
  Serial.printf("distance %8.2f mm  (%.3f m)   median(%u) %8.2f mm", mm, mm / 1000.0f, histN, med);
  if (sensorHeightMm > 0) Serial.printf("   level %.1f mm", sensorHeightMm - med);
  Serial.println();
  if (mm == 0 && !zeroWarned) {
    zeroWarned = true;
    Serial.println("  note: 0 means no target found, or the sensor is not calibrated (manual 9.5). Check the view is clear, see 't' command.");
  }
}

static void onFrame(uint8_t k) {
  if (k == 1) {
    if (plen == 4) { float f; memcpy(&f, pay, 4); onData(f); }
    else badFrames++;
  } else {
    ackLen = plen; memcpy(ackBuf, pay, plen < sizeof(ackBuf) ? plen : sizeof(ackBuf)); ackSeen = true;
  }
}

static void feed(uint8_t b) {
  lastByteMs = millis();
  if (rawDump) Serial.printf("%02X ", b);
  switch (st) {
    case S_HUNT:
      sr[0] = sr[1]; sr[1] = sr[2]; sr[2] = sr[3]; sr[3] = b;
      if (match4(sr, HDR_DATA)) { kind = 1; st = S_LEN; lenN = 0; }
      else if (match4(sr, HDR_CMD)) { kind = 2; st = S_LEN; lenN = 0; }
      break;
    case S_LEN:
      lenB[lenN++] = b;
      if (lenN == 2) {
        plen = lenB[0] | (lenB[1] << 8);
        if (kind == 1 && plen == 0x0400) plen = 4;       // manual shows "00 04" in one place: accept both byte orders
        if (plen == 0 || plen > sizeof(pay)) { badFrames++; st = S_HUNT; }
        else { pgot = 0; st = S_PAY; }
      }
      break;
    case S_PAY:
      pay[pgot++] = b;
      if (pgot == plen) { st = S_END; endN = 0; }
      break;
    case S_END:
      endB[endN++] = b;
      if (endN == 4) {
        if (match4(endB, kind == 1 ? END_DATA : END_CMD)) onFrame(kind); else badFrames++;
        st = S_HUNT; sr[0] = sr[1] = sr[2] = sr[3] = 0;
      }
      break;
  }
}

static void pump() { while (Serial1.available()) feed((uint8_t)Serial1.read()); }

// ---------------- commands ----------------
static bool sendAndWait(uint16_t cmd, const uint8_t* val, uint8_t vlen, uint32_t timeoutMs) {
  uint8_t f[24]; uint8_t n = 0;
  memcpy(f, HDR_CMD, 4); n = 4;
  uint16_t l = 2 + vlen; f[n++] = l & 0xFF; f[n++] = l >> 8;
  f[n++] = cmd & 0xFF; f[n++] = cmd >> 8;
  for (uint8_t i = 0; i < vlen; i++) f[n++] = val[i];
  memcpy(f + n, END_CMD, 4); n += 4;
  ackSeen = false;
  Serial1.write(f, n);
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    pump();
    if (ackSeen) {
      uint16_t w = ackBuf[0] | (ackBuf[1] << 8);
      if (w == (cmd | 0x0100)) return true;
      ackSeen = false;                                    // some other frame, keep waiting
    }
    delay(1);
  }
  return false;
}

static bool statusOk() { return ackLen >= 4 && ackBuf[2] == 0 && ackBuf[3] == 0; }

static bool cfgBegin() {
  const uint8_t v[2] = {0x01, 0x00};
  if (!sendAndWait(0x00FF, v, 2, 800) || !statusOk()) { Serial.println("  enable-config failed (no ACK). Check wiring and baud."); return false; }
  return true;
}
static void cfgEnd() {
  if (!sendAndWait(0x00FE, nullptr, 0, 800)) Serial.println("  warning: no ACK to end-config");
}

static void cmdSet(const char* name, uint16_t cmd, uint16_t value, uint32_t timeoutMs = 800) {
  quiet = true;
  if (cfgBegin()) {
    uint8_t v[2] = {(uint8_t)(value & 0xFF), (uint8_t)(value >> 8)};
    bool ok = sendAndWait(cmd, v, 2, timeoutMs);
    Serial.printf("%s %u: %s\n", name, value, (ok && statusOk()) ? "OK" : "FAILED");
    cfgEnd();
  }
  quiet = false;
}

static void cmdVersion() {
  quiet = true;
  if (cfgBegin()) {
    if (sendAndWait(0x0000, nullptr, 0, 800) && ackLen >= 8)
      Serial.printf("firmware v%u.%u.%u\n", ackBuf[2] | (ackBuf[3] << 8), ackBuf[4] | (ackBuf[5] << 8), ackBuf[6] | (ackBuf[7] << 8));
    else Serial.println("firmware: no reply");
    cfgEnd();
  }
  quiet = false;
}

static void cmdPeriod() {
  quiet = true;
  if (cfgBegin()) {
    if (sendAndWait(0x0070, nullptr, 0, 800) && ackLen >= 6)
      Serial.printf("report period: %lu ms\n", (unsigned long)(ackBuf[2] | (ackBuf[3] << 8) | (ackBuf[4] << 16) | ((uint32_t)ackBuf[5] << 24)));
    else Serial.println("report period: no reply");
    cfgEnd();
  }
  quiet = false;
}

static void help() {
  Serial.println(F(
    "\nCommands (end with Enter):\n"
    "  h          this help\n"
    "  v          read firmware version\n"
    "  p          read report period\n"
    "  c <ms>     set report period, 50..1000 ms (default 160)\n"
    "  n <mm>     set minimum detection distance, 150..10500 (default 250)\n"
    "  x <mm>     set maximum detection distance, 150..10500 (default 7500)\n"
    "  T          update threshold (calibration). ONLY with the antenna facing open sky or\n"
    "             absorber, nothing metal behind it. Factory units are already calibrated.\n"
    "  l <mm>     sensor height above riverbed/reference; prints level = height - distance\n"
    "  r          toggle raw hex dump of incoming bytes\n"
    "  s          print statistics\n"));
}

static void stats() {
  Serial.printf("frames ok %lu, bad %lu, last byte %lu ms ago\n", (unsigned long)goodFrames, (unsigned long)badFrames, (unsigned long)(millis() - lastByteMs));
}

static void handleLine(String s) {
  s.trim(); if (!s.length()) return;
  char c = s[0]; long v = s.substring(1).toInt();
  switch (c) {
    case 'h': help(); break;
    case 'v': cmdVersion(); break;
    case 'p': cmdPeriod(); break;
    case 'c': if (v >= 50 && v <= 1000) cmdSet("report period", 0x0071, v); else Serial.println("range 50..1000 ms"); break;
    case 'n': if (v >= 150 && v <= 10500) cmdSet("min distance", 0x0074, v); else Serial.println("range 150..10500 mm"); break;
    case 'x': if (v >= 150 && v <= 10500) cmdSet("max distance", 0x0075, v); else Serial.println("range 150..10500 mm"); break;
    case 'T':
      Serial.println("updating threshold, please wait...");
      quiet = true;
      if (cfgBegin()) { bool ok = sendAndWait(0x0072, nullptr, 0, 15000); Serial.printf("update threshold: %s\n", (ok && statusOk()) ? "OK" : "FAILED"); cfgEnd(); }
      quiet = false; break;
    case 'l': sensorHeightMm = v; Serial.printf("sensor height %.0f mm%s\n", sensorHeightMm, v > 0 ? " (level = height - median distance)" : " (level display off)"); break;
    case 'r': rawDump = !rawDump; Serial.printf("\nraw dump %s\n", rawDump ? "ON" : "OFF"); break;
    case 's': stats(); break;
    default: Serial.println("unknown command, h for help");
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(800);
  Serial1.setRxBufferSize(512);
  Serial1.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX, RADAR_TX);
  lastByteMs = millis();
  Serial.println("\nHLK-LD2413 test. RX=GPIO" + String(RADAR_RX) + " TX=GPIO" + String(RADAR_TX) + " @ " + String(RADAR_BAUD));
  help();
}

void loop() {
  pump();
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; }
    else line += ch;
  }
  uint32_t now = millis();
  if (now - lastStatMs >= 5000) {
    lastStatMs = now;
    if (now - lastByteMs > 3000)
      Serial.println("no data from the sensor: check 3V3/GND, OT1 -> RADAR_RX, RX -> RADAR_TX, and that nothing else holds the UART");
    else if (!quiet)
      Serial.printf("  [%.1f frames/s, bad %lu]\n", (goodFrames - lastFrames) / 5.0f, (unsigned long)badFrames);
    lastFrames = goodFrames;
  }
}
