/*
  RAGASA Station - Combined Firmware for ESP32-S3
  Radar-Assisted Gauging and Analysis of Streamflow

  Hardware:
  - ESP32-S3 Dev Module (or ESP32-S3 SuperMini)
  - HLK-LD2413 24 GHz FMCW radar (water level/distance) -> UART1 GPIO17/18
  - CDM324 24 GHz Doppler radar (surface velocity) -> ADC GPIO4
  - DS3231 RTC (I2C, GPIO21/22) - HIGHLY RECOMMENDED for headless deployment
  - MicroSD card (SPI, GPIO5/14/19/23) - HIGHLY RECOMMENDED for headless logging
  - 2S2P 32650 LiFePO4 pack + LT1963 3.3V regulator + 20W 18V solar + MPPT

  Features:
  - Sensor auto-detection (runs without sensors attached)
  - Full RAGASA pipeline (Eq 1-5 from thesis) on-device
  - Headless logging to SD (circular, survives power loss)
  - DS3231 timestamps (ISO 8601), fallback to relative + boot_epoch
  - WiFi AP + WebServer: live ADC scope (/api/samples), FFT, discharge, calibration UI
  - Real .xlsx export built IN THE BROWSER (embedded xlsx_writer.js served at /x.js,
    works on phone/tablet offline - the AP has no internet)
  - Device CSV stream: /log.csv (today's SD file, or RAM log if no SD)
  - Calibration persisted to NVS (survives reboot)
  - Low-power modes between samples
  - Battery voltage monitoring (ADC)

  Deployment: 1 month unattended, researchers visit for maintenance/data retrieval
*/

// ============================================================================
// CONFIGURATION - EDIT THESE FOR YOUR DEPLOYMENT
// ============================================================================

// --- Hardware toggles (set to 1 to enable, 0 to disable) ---
#define USE_DS3231        1    // DS3231 RTC on I2C (GPIO21=SDA, GPIO22=SCL)
#define USE_SD_CARD       1    // MicroSD card (SPI or SDIO)
#define USE_BATTERY_ADC   1    // Monitor battery voltage via ADC (divider on GPIO1)

// --- Sensor pins ---
#define LD2413_RX         18   // UART1 RX <- LD2413 OT1 (TX)
#define LD2413_TX         17   // UART1 TX -> LD2413 RX
#define LD2413_BAUD       115200

#define CDM324_ADC_PIN    4    // ADC1_CH0 (GPIO4) - IF signal from CDM324 amplifier
#define FS_HZ             8000 // Doppler sampling rate

#define BATT_ADC_PIN      1    // ADC1_CH1 (GPIO1) - battery voltage divider
#define BATT_DIVIDER_RATIO 11.0f // (R1+R2)/R2 for 2S LiFePO4 (max ~7.2V -> 3.3V)

// --- SD Card pins (SPI) ---
// NOTE: SD_SCK must NOT be 18 - GPIO18 is LD2413_RX. GPIO14 is free on ESP32-S3.
#define SD_CS             5
#define SD_MOSI           23
#define SD_MISO           19
#define SD_SCK            14

// --- RAGASA Pipeline Constants (from reference_pipeline.py) ---
#define F0_GHZ            24.125f
#define C_LIGHT           299792458.0f
#define BEAM_ANGLE_DEG    45.0f
#define V_MIN_MS          0.15f
#define MARGIN_MIN_DB     10.0f
#define DOPPLER_N         4096   // FFT size for velocity (512 ms at 8 kHz)
#define DOPPLER_BAND_LO   5.0f
#define DOPPLER_BAND_HI   1200.0f

// Calibration coefficients (defaults; overridden via web UI, persisted to NVS)
// NOTE: these must be VARIABLES (not #define) because loadCalibration()/
// saveCalibration()/handleApiCalibrate() assign to them.
float ALPHA_COEFF = 0.80f;   // velocity coefficient (α)
float BETA_COEFF  = 1.0f;    // footprint factor (β)
float BED_DY      = 1.0f;    // bed station spacing (m)

// --- Derived constants ---
#define HZ_PER_MS         (2.0f * F0_GHZ * 1e9f * sinf(BEAM_ANGLE_DEG * PI / 180.0f) / C_LIGHT) // ~113.7 Hz per m/s
#define KMH_PER_HZ        (3.6f / HZ_PER_MS)

// --- Bed survey (EDIT FOR YOUR SITE) ---
// Survey stations: bed elevation z_i (meters, site datum), spacing dy (meters)
// Example: 5 stations at 1m spacing
#ifndef BED_STATIONS
#define BED_STATIONS 5
#endif
// Default bed elevations (meters, site datum) - OVERRIDE IN CALIBRATION UI
float bed_z[BED_STATIONS] = {2.0f, 1.0f, 0.5f, 0.8f, 1.5f};

// --- H_datum: radar reference elevation (meters, site datum) ---
// Stage h = H_datum - distance. Set during installation.
float H_datum = 3.0f;

// --- Logging & Timing ---
#define MEASUREMENT_INTERVAL_MS  10000  // 10 s between full pipeline runs
#define SD_FLUSH_INTERVAL_MS     30000  // flush SD every 30 s
#define RING_SIZE                16384  // Doppler ring buffer (16k samples = 2.048 s)
#define MAX_LOG_ENTRIES_RAM      200    // RAM circular log entries (fallback if no SD)

// --- WiFi AP ---
#define AP_SSID           "RAGASA-Station"
#define AP_PASS           "ragasa2024"   // 8+ chars
#define HOSTNAME          "ragasa"

// --- NVS Keys for calibration persistence ---
#define NVS_NAMESPACE     "ragasa"
#define NVS_KEY_H_DATUM   "h_datum"
#define NVS_KEY_BED_Z     "bed_z"
#define NVS_KEY_BED_DY    "bed_dy"
#define NVS_KEY_BED_N     "bed_n"
#define NVS_KEY_ALPHA     "alpha"
#define NVS_KEY_BETA      "beta"
#define NVS_KEY_BOOT_EPOCH "boot_epoch"

// ============================================================================
// INCLUDES
// ============================================================================
#include <Arduino.h>
#include "soc/soc_caps.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <Preferences.h>
#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <math.h>

#include "xlsx_writer.h"  // embedded JS (served at /x.js): in-browser XLSX writer, no CDN needed

#if USE_DS3231
#include <RTClib.h>
#endif

// ============================================================================
// ADC2/WiFi CONFLICT CHECK (Classic ESP32 only)
// ============================================================================
#if CONFIG_IDF_TARGET_ESP32 && (CDM324_ADC_PIN == 0 || CDM324_ADC_PIN == 2 || CDM324_ADC_PIN == 4 || \
                                CDM324_ADC_PIN == 12 || CDM324_ADC_PIN == 13 || CDM324_ADC_PIN == 14 || \
                                CDM324_ADC_PIN == 15 || CDM324_ADC_PIN == 25 || CDM324_ADC_PIN == 26 || \
                                CDM324_ADC_PIN == 27)
#error "CDM324_ADC_PIN is on ADC2, which does not work with Wi-Fi on classic ESP32. Use ADC1 pin: GPIO32,33,34,35,36,39."
#endif

// ============================================================================
// GLOBAL STATE
// ============================================================================

// --- RAGASA Pipeline State ---
// NOTE: this struct MUST stay above the first function definition in this
// .ino. The Arduino builder auto-generates prototypes and inserts them just
// before the first function definition; a prototype referencing a type
// declared later in the file fails to compile ("'PipelineResult' does not
// name a type").
struct PipelineResult {
  uint32_t timestamp;      // epoch seconds (RTC or boot-relative)
  float distance_m;        // from LD2413
  float stage_m;           // water level = H_datum - distance
  float velocity_ms;       // surface velocity
  float centre_hz;         // Doppler centroid frequency
  float margin_db;         // spectral peak margin
  float area_m2;           // wetted cross-section
  float discharge_m3s;     // Q = alpha * beta * v * A
  char flags[16];          // "OK", "L", "N", "L|N"
  bool valid;              // all sensors OK
  bool ld_ok;
  bool doppler_ok;
} lastResult;

// --- Sampling (Doppler) ---
static uint16_t dopplerRing[RING_SIZE];
static volatile uint32_t dopplerTotal = 0;
static volatile uint32_t isrCount = 0;
static TaskHandle_t samplerHandle = nullptr;
static hw_timer_t *tmr = nullptr;

void IRAM_ATTR onTimer() {
  isrCount++;
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(samplerHandle, &woken);
  if (woken) portYIELD_FROM_ISR();
}

void samplerTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdFALSE, portMAX_DELAY);
    uint16_t v = analogRead(CDM324_ADC_PIN);
    uint32_t t = dopplerTotal;
    dopplerRing[t & (RING_SIZE - 1)] = v;
    dopplerTotal = t + 1;
  }
}

// --- LD2413 Distance Sensor ---
static const uint8_t HDR_DATA[4] = {0xF4, 0xF3, 0xF2, 0xF1};
static const uint8_t END_DATA[4] = {0xF8, 0xF7, 0xF6, 0xF5};
static const uint8_t HDR_CMD[4]  = {0xFD, 0xFC, 0xFB, 0xFA};
static const uint8_t END_CMD[4]  = {0x04, 0x03, 0x02, 0x01};

enum { S_HUNT, S_LEN, S_PAY, S_END };
static uint8_t ldState = S_HUNT, ldKind = 0;
static uint8_t ldSr[4], ldLenB[2], ldLenN, ldEndB[4], ldEndN;
static uint16_t ldPlen, ldPgot;
static uint8_t ldPay[40];

static float lastDistanceM = NAN;
static uint32_t lastDistanceMs = 0;
static bool ld2413Present = false;
static uint32_t ldGoodFrames = 0, ldBadFrames = 0, ldLastByteMs = 0;
static float ldHist[5]; static uint8_t ldHistN = 0, ldHistI = 0;

bool match4(const uint8_t* a, const uint8_t* b) {
  return a[0]==b[0] && a[1]==b[1] && a[2]==b[2] && a[3]==b[3];
}

void onLdData(float mm) {
  ldGoodFrames++;
  ldHist[ldHistI] = mm; ldHistI = (ldHistI + 1) % 5; if (ldHistN < 5) ldHistN++;

  // Median filter
  float t[5]; for (uint8_t i = 0; i < ldHistN; i++) t[i] = ldHist[i];
  for (uint8_t i = 0; i < ldHistN; i++) for (uint8_t j = i+1; j < ldHistN; j++) if (t[j] < t[i]) { float x=t[i]; t[i]=t[j]; t[j]=x; }
  float med = t[ldHistN / 2];

  lastDistanceM = med / 1000.0f;  // store meters
  lastDistanceMs = millis();
}

void onLdFrame(uint8_t k) {
  if (k == 1) {
    if (ldPlen == 4) { float f; memcpy(&f, ldPay, 4); onLdData(f); }
    else ldBadFrames++;
  }
}

void feedLd(uint8_t b) {
  ldLastByteMs = millis();
  switch (ldState) {
    case S_HUNT:
      ldSr[0]=ldSr[1]; ldSr[1]=ldSr[2]; ldSr[2]=ldSr[3]; ldSr[3]=b;
      if (match4(ldSr, HDR_DATA)) { ldKind=1; ldState=S_LEN; ldLenN=0; }
      else if (match4(ldSr, HDR_CMD)) { ldKind=2; ldState=S_LEN; ldLenN=0; }
      break;
    case S_LEN:
      ldLenB[ldLenN++] = b;
      if (ldLenN == 2) {
        ldPlen = ldLenB[0] | (ldLenB[1] << 8);
        if (ldKind == 1 && ldPlen == 0x0400) ldPlen = 4;
        if (ldPlen == 0 || ldPlen > sizeof(ldPay)) { ldBadFrames++; ldState = S_HUNT; }
        else { ldPgot = 0; ldState = S_PAY; }
      }
      break;
    case S_PAY:
      ldPay[ldPgot++] = b;
      if (ldPgot == ldPlen) { ldState = S_END; ldEndN = 0; }
      break;
    case S_END:
      ldEndB[ldEndN++] = b;
      if (ldEndN == 4) {
        if (match4(ldEndB, ldKind==1 ? END_DATA : END_CMD)) onLdFrame(ldKind); else ldBadFrames++;
        ldState = S_HUNT; ldSr[0]=ldSr[1]=ldSr[2]=ldSr[3]=0;
      }
      break;
  }
}

void pumpLd() { while (Serial1.available()) feedLd((uint8_t)Serial1.read()); }

// --- DS3231 RTC ---
#if USE_DS3231
RTC_DS3231 rtc;
bool rtcPresent = false;
#endif

// --- SD Card ---
#if USE_SD_CARD
bool sdPresent = false;
File logFile;
char logFileName[32];
uint32_t lastSdFlush = 0;
#endif

// --- Battery Monitor ---
#if USE_BATTERY_ADC
float batteryVoltage = 0.0f;
uint32_t lastBattRead = 0;
#endif

static float recentVelocities[50];
static uint8_t recentVelCount = 0, recentVelIdx = 0;
static uint32_t bootEpoch = 0;  // Unix time at boot (from RTC or NTP or manual)

// --- FFT Buffers (Doppler) ---
static float fftRe[DOPPLER_N], fftIm[DOPPLER_N];
static float hannWin[DOPPLER_N];
static float cosTable[DOPPLER_N/2], sinTable[DOPPLER_N/2];

// --- Web Server ---
static WebServer server(80);
static Preferences prefs;

// --- RAM Circular Log (fallback) ---
struct LogEntry {
  uint32_t ts;
  float dist, stage, vel, hz, margin, area, Q;
  char flags[16];
  bool valid;
} ramLog[MAX_LOG_ENTRIES_RAM];
static uint16_t ramLogHead = 0, ramLogCount = 0;

// --- System Stats ---
static uint32_t bootTime = 0;
static uint32_t pipelineRuns = 0, pipelineErrors = 0;
static uint32_t lastPipelineMs = 0;
static uint32_t freeHeapMin = 0;

// ============================================================================
// UTILITY FUNCTIONS
// ============================================================================

// XML escape
String escXml(const String& s) {
  String out = s;
  out.replace("&", "&amp;");
  out.replace("<", "&lt;");
  out.replace(">", "&gt;");
  out.replace("\"", "&quot;");
  // Remove control chars
  for (int i = 0; i < out.length(); i++) {
    char c = out[i];
    if (c < 0x20 && c != '\t' && c != '\n' && c != '\r') { out.remove(i); i--; }
  }
  return out;
}

// Format timestamp as ISO 8601
String formatTimestamp(uint32_t ts) {
  if (ts == 0) return "N/A";
  struct tm* tm = gmtime((time_t*)&ts);
  char buf[32];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
           tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
           tm->tm_hour, tm->tm_min, tm->tm_sec);
  return String(buf);
}

// Get current timestamp (RTC or boot-relative)
uint32_t getTimestamp() {
#if USE_DS3231
  if (rtcPresent) {
    DateTime now = rtc.now();
    return now.unixtime();
  }
#endif
  return bootEpoch + (millis() / 1000);
}

// ============================================================================
// FFT (Cooley-Tukey, iterative, in-place)
// ============================================================================
void fft(float* re, float* im, int n) {
  // Bit-reverse
  for (int i = 1, j = 0; i < n; i++) {
    int b = n >> 1;
    for (; j & b; b >>= 1) j ^= b;
    j ^= b;
    if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
  }
  // Cooley-Tukey
  for (int len = 2; len <= n; len <<= 1) {
    int h = len >> 1, step = n / len;
    for (int i = 0; i < n; i += len) {
      for (int k = 0; k < h; k++) {
        float wr = cosTable[k * step], wi = sinTable[k * step];
        int p = i + k, q = p + h;
        float vr = re[q] * wr - im[q] * wi;
        float vi = re[q] * wi + im[q] * wr;
        re[q] = re[p] - vr; im[q] = im[p] - vi;
        re[p] += vr;        im[p] += vi;
      }
    }
  }
}

// ============================================================================
// DOPPLER VELOCITY ESTIMATION (Eq. 1-2 from reference_pipeline.py)
// ============================================================================
bool dopplerVelocity(float& v_out, float& fc_out, float& margin_out) {
  if (dopplerTotal < DOPPLER_N) return false;

  uint32_t t = dopplerTotal;
  uint32_t s0 = t - DOPPLER_N;

  // Copy to float, remove DC, apply Hann window
  double sum = 0;
  for (int i = 0; i < DOPPLER_N; i++) {
    float v = dopplerRing[(s0 + i) & (RING_SIZE - 1)];
    sum += v;
    fftRe[i] = (v - (float)(sum / (i+1))) * hannWin[i]; // running mean approx
    fftIm[i] = 0;
  }
  float mean = sum / DOPPLER_N;
  // Re-apply with correct mean
  for (int i = 0; i < DOPPLER_N; i++) {
    float v = dopplerRing[(s0 + i) & (RING_SIZE - 1)];
    fftRe[i] = (v - mean) * hannWin[i];
    fftIm[i] = 0;
  }

  fft(fftRe, fftIm, DOPPLER_N);

  // Power spectrum
  float binHz = (float)FS_HZ / DOPPLER_N; // ~1.953 Hz
  int kmin = (int)ceilf(DOPPLER_BAND_LO * DOPPLER_N / FS_HZ);
  int kmax = (int)(DOPPLER_BAND_HI * DOPPLER_N / FS_HZ);
  if (kmax > DOPPLER_N/2 - 1) kmax = DOPPLER_N/2 - 1;
  if (kmin < 1) kmin = 1;

  float peakPow = -1, peakBin = -1;
  float totalPow = 0;
  int validBins = 0;

  for (int k = kmin; k <= kmax; k++) {
    float mag = hypotf(fftRe[k], fftIm[k]);
    float pow = mag * mag;
    totalPow += pow;
    validBins++;
    if (pow > peakPow) { peakPow = pow; peakBin = k; }
  }

  if (peakBin < 0 || validBins == 0) return false;

  // Bins within 6 dB of peak (power >= peak / 3.98)
  float threshold = peakPow / 3.98f;
  float fcNum = 0, fcDen = 0;
  for (int k = kmin; k <= kmax; k++) {
    float mag = hypotf(fftRe[k], fftIm[k]);
    float pow = mag * mag;
    if (pow >= threshold) {
      float f = k * binHz;
      fcNum += f * pow;
      fcDen += pow;
    }
  }
  if (fcDen == 0) return false;

  fc_out = fcNum / fcDen;
  v_out = fc_out / HZ_PER_MS;

  // Margin: peak vs median band power
  // pw must hold kmax-kmin+1 bins (up to DOPPLER_N/2); static to keep it off the task stack.
  static float pw[DOPPLER_N / 2];
  int pc = 0;
  for (int k = kmin; k <= kmax; k++) {
    float m = hypotf(fftRe[k], fftIm[k]);
    pw[pc++] = m * m;
  }
  for (int i = 0; i < pc; i++)
    for (int j = i + 1; j < pc; j++)
      if (pw[j] < pw[i]) { float t = pw[i]; pw[i] = pw[j]; pw[j] = t; }
  float medianPow = pw[pc / 2];
  margin_out = 10.0f * log10f(peakPow / max(medianPow, 1e-10f));

  return true;
}

// ============================================================================
// WETTED AREA (Eq. 3)
// ============================================================================
float wettedArea(float h) {
  float A = 0;
  for (int i = 0; i < BED_STATIONS; i++) {
    float d = h - bed_z[i];
    if (d > 0) A += d;
  }
  return A * BED_DY;
}

// ============================================================================
// MAD OUTLIER FLAG (Eq. 5 - for velocity)
// ============================================================================
bool madFlag(float v) {
  if (recentVelCount < 5) return false; // need minimum samples
  float med, mad;
  { float t[50]; for(int i=0;i<recentVelCount;i++) t[i]=recentVelocities[i];
    for(int i=0;i<recentVelCount;i++)for(int j=i+1;j<recentVelCount;j++)if(t[j]<t[i]){float x=t[i];t[i]=t[j];t[j]=x;}
    med = t[recentVelCount/2];
    for(int i=0;i<recentVelCount;i++) t[i] = fabsf(t[i] - med);
    for(int i=0;i<recentVelCount;i++)for(int j=i+1;j<recentVelCount;j++)if(t[j]<t[i]){float x=t[i];t[i]=t[j];t[j]=x;}
    mad = t[recentVelCount/2]; }
  if (mad == 0) return false;
  float M = 0.6745f * (v - med) / mad;
  return fabsf(M) > 3.5f;
}

// ============================================================================
// FULL PIPELINE RUN
// ============================================================================
void runPipeline() {
  pipelineRuns++;
  lastPipelineMs = millis();

  PipelineResult r = {0};
  r.timestamp = getTimestamp();
  r.ld_ok = ld2413Present && !isnan(lastDistanceM) && (millis() - lastDistanceMs < 5000);
  r.doppler_ok = false;
  r.valid = false;

  // Distance / Stage
  if (r.ld_ok) {
    r.distance_m = lastDistanceM;
    r.stage_m = H_datum - r.distance_m;
  } else {
    r.distance_m = NAN;
    r.stage_m = NAN;
  }

  // Velocity
  float v, fc, margin;
  if (dopplerVelocity(v, fc, margin)) {
    r.velocity_ms = v;
    r.centre_hz = fc;
    r.margin_db = margin;
    r.doppler_ok = true;
  } else {
    r.velocity_ms = NAN;
    r.centre_hz = NAN;
    r.margin_db = -100;
  }

  // Wetted area
  if (r.ld_ok && !isnan(r.stage_m)) {
    r.area_m2 = wettedArea(r.stage_m);
  } else {
    r.area_m2 = 0;
  }

  // Discharge Q = alpha * beta * v * A
  if (r.ld_ok && r.doppler_ok && !isnan(r.velocity_ms) && !isnan(r.stage_m)) {
    r.discharge_m3s = ALPHA_COEFF * BETA_COEFF * r.velocity_ms * r.area_m2;
    r.valid = true;
  } else {
    r.discharge_m3s = NAN;
  }

  // Flags
  char flags[16] = "";
  if (!r.doppler_ok || isnan(r.velocity_ms) || r.velocity_ms < V_MIN_MS) strcat(flags, "L");
  if (r.doppler_ok && r.margin_db < MARGIN_MIN_DB) { if (flags[0]) strcat(flags, "|"); strcat(flags, "N"); }
  if (!r.ld_ok) { if (flags[0]) strcat(flags, "|"); strcat(flags, "D"); }
  if (flags[0] == 0) strcpy(flags, "OK");
  strncpy(r.flags, flags, sizeof(r.flags));

  // MAD flag on velocity (kept in data, not dropped)
  if (r.doppler_ok && !isnan(r.velocity_ms)) {
    if (madFlag(r.velocity_ms)) {
      if (flags[0] && strcmp(flags, "OK") != 0) strcat(r.flags, "|");
      else if (strcmp(r.flags, "OK") == 0) r.flags[0] = 0;
      strcat(r.flags, "M");
    }
    // Store for MAD
    recentVelocities[recentVelIdx] = r.velocity_ms;
    recentVelIdx = (recentVelIdx + 1) % 50;
    if (recentVelCount < 50) recentVelCount++;
  }

  lastResult = r;
  if (!r.doppler_ok || !r.ld_ok) pipelineErrors++;

  // Log to SD
#if USE_SD_CARD
  if (sdPresent) logToSd(r);
#endif
  // Log to RAM
  logToRam(r);

  // Serial output
  if (r.valid) {
    Serial.printf("[%s] Q=%.3f m3/s  v=%.2f m/s  h=%.2f m  A=%.2f m2  dist=%.2f m  fc=%.1f Hz  margin=%.1f dB  flags=%s\n",
                  formatTimestamp(r.timestamp).c_str(), r.discharge_m3s, r.velocity_ms, r.stage_m,
                  r.area_m2, r.distance_m, r.centre_hz, r.margin_db, r.flags);
  } else {
    Serial.printf("[%s] INCOMPLETE: ld_ok=%d doppler_ok=%d v=%.2f h=%.2f flags=%s\n",
                  formatTimestamp(r.timestamp).c_str(), r.ld_ok, r.doppler_ok, r.velocity_ms, r.stage_m, r.flags);
  }

  if (freeHeapMin == 0 || ESP.getFreeHeap() < freeHeapMin) freeHeapMin = ESP.getFreeHeap();
}

// ============================================================================
// SD CARD LOGGING
// ============================================================================
#if USE_SD_CARD
void initSdCard() {
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (!SD.begin(SD_CS)) {
    Serial.println("SD card: FAILED (check wiring, CS pin)");
    sdPresent = false;
    return;
  }
  sdPresent = true;
  uint8_t type = SD.cardType();
  Serial.printf("SD card: OK, type=%d, size=%.1f MB\n", type, SD.cardSize() / 1e6);

  // Create log file with date
  uint32_t ts = getTimestamp();
  struct tm* tm = gmtime((time_t*)&ts);
  snprintf(logFileName, sizeof(logFileName), "/log_%04d%02d%02d.csv",
           tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday);

  logFile = SD.open(logFileName, FILE_APPEND);
  if (!logFile) {
    Serial.println("SD: Failed to open log file");
    sdPresent = false;
    return;
  }
  // Write header if new file
  if (logFile.size() == 0) {
    logFile.println("timestamp_iso,distance_m,stage_m,velocity_ms,centre_hz,margin_db,area_m2,discharge_m3s,flags,valid");
  }
  logFile.flush();
  lastSdFlush = millis();
}

void logToSd(const PipelineResult& r) {
  if (!sdPresent || !logFile) return;

  String iso = formatTimestamp(r.timestamp);
  logFile.printf("%s,%.3f,%.3f,%.3f,%.1f,%.1f,%.3f,%.3f,%s,%d\n",
                 iso.c_str(), r.distance_m, r.stage_m, r.velocity_ms,
                 r.centre_hz, r.margin_db, r.area_m2, r.discharge_m3s,
                 r.flags, r.valid ? 1 : 0);

  if (millis() - lastSdFlush > SD_FLUSH_INTERVAL_MS) {
    logFile.flush();
    lastSdFlush = millis();
  }

  // Rotate file daily
  uint32_t ts = getTimestamp();
  struct tm* tm = gmtime((time_t*)&ts);
  char expected[32];
  snprintf(expected, sizeof(expected), "/log_%04d%02d%02d.csv",
           tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday);
  if (strcmp(logFileName, expected) != 0) {
    logFile.close();
    snprintf(logFileName, sizeof(logFileName), "%s", expected);
    logFile = SD.open(logFileName, FILE_APPEND);
    if (logFile && logFile.size() == 0) {
      logFile.println("timestamp_iso,distance_m,stage_m,velocity_ms,centre_hz,margin_db,area_m2,discharge_m3s,flags,valid");
    }
  }
}
#else
void logToSd(const PipelineResult&) {}
void initSdCard() { sdPresent = false; }
#endif

// ============================================================================
// RAM LOGGING (fallback)
// ============================================================================
void logToRam(const PipelineResult& r) {
  LogEntry& e = ramLog[ramLogHead];
  e.ts = r.timestamp;
  e.dist = r.distance_m; e.stage = r.stage_m; e.vel = r.velocity_ms;
  e.hz = r.centre_hz; e.margin = r.margin_db; e.area = r.area_m2; e.Q = r.discharge_m3s;
  strncpy(e.flags, r.flags, sizeof(e.flags));
  e.valid = r.valid;
  ramLogHead = (ramLogHead + 1) % MAX_LOG_ENTRIES_RAM;
  if (ramLogCount < MAX_LOG_ENTRIES_RAM) ramLogCount++;
}

// ============================================================================
// BATTERY MONITOR
// ============================================================================
#if USE_BATTERY_ADC
void readBattery() {
  if (millis() - lastBattRead < 10000) return; // every 10s
  lastBattRead = millis();
  int raw = analogRead(BATT_ADC_PIN);
  batteryVoltage = (raw * 3.3f / 4095.0f) * BATT_DIVIDER_RATIO;
}
#else
void readBattery() {}
#endif

// ============================================================================
// NVS CALIBRATION PERSISTENCE
// ============================================================================
void loadCalibration() {
  prefs.begin(NVS_NAMESPACE, true); // read-only
  H_datum = prefs.getFloat(NVS_KEY_H_DATUM, H_datum);
  BED_DY = prefs.getFloat(NVS_KEY_BED_DY, BED_DY);
  // Bed elevations stored as blob
  size_t len = prefs.getBytesLength(NVS_KEY_BED_Z);
  if (len == BED_STATIONS * sizeof(float)) {
    prefs.getBytes(NVS_KEY_BED_Z, bed_z, len);
  }
  ALPHA_COEFF = prefs.getFloat(NVS_KEY_ALPHA, ALPHA_COEFF);
  BETA_COEFF = prefs.getFloat(NVS_KEY_BETA, BETA_COEFF);
  bootEpoch = prefs.getULong(NVS_KEY_BOOT_EPOCH, 0);
  prefs.end();
  Serial.println("Calibration loaded from NVS");
}

void saveCalibration() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putFloat(NVS_KEY_H_DATUM, H_datum);
  prefs.putFloat(NVS_KEY_BED_DY, BED_DY);
  prefs.putBytes(NVS_KEY_BED_Z, bed_z, BED_STATIONS * sizeof(float));
  prefs.putFloat(NVS_KEY_ALPHA, ALPHA_COEFF);
  prefs.putFloat(NVS_KEY_BETA, BETA_COEFF);
  prefs.putULong(NVS_KEY_BOOT_EPOCH, bootEpoch);
  prefs.end();
  Serial.println("Calibration saved to NVS");
}

// ============================================================================
// SENSOR DETECTION
// ============================================================================
void detectSensors() {
  // LD2413: try to read for 2 seconds
  Serial.println("Detecting LD2413...");
  uint32_t t0 = millis();
  ldGoodFrames = ldBadFrames = 0;
  while (millis() - t0 < 2000) {
    pumpLd();
    delay(1);
  }
  if (ldGoodFrames > 5) {
    ld2413Present = true;
    Serial.printf("LD2413: FOUND (%lu good frames)\n", ldGoodFrames);
  } else {
    ld2413Present = false;
    Serial.println("LD2413: NOT FOUND (check wiring: OT1->GPIO18, RX->GPIO17, 3.3V/GND)");
  }

  // CDM324: check ADC signal
  Serial.println("Detecting CDM324 (Doppler)...");
  int samples[100];
  for (int i = 0; i < 100; i++) {
    samples[i] = analogRead(CDM324_ADC_PIN);
    delay(1);
  }
  int mn = 4095, mx = 0; long sum = 0;
  for (int i = 0; i < 100; i++) { if (samples[i] < mn) mn = samples[i]; if (samples[i] > mx) mx = samples[i]; sum += samples[i]; }
  float mean = sum / 100.0f;
  float vpp = (mx - mn) * 3.3f / 4095.0f;
  bool cdmOk = (vpp > 0.05f) && (mean > 500 && mean < 3500); // reasonable signal
  Serial.printf("CDM324: mean=%.0f counts (%.2fV) Vpp=%.3fV -> %s\n",
                mean, mean*3.3/4095, vpp, cdmOk ? "OK" : "NO SIGNAL");

  // DS3231
#if USE_DS3231
  Wire.begin(21, 22);
  if (rtc.begin()) {
    rtcPresent = true;
    DateTime now = rtc.now();
    bootEpoch = now.unixtime() - (millis() / 1000);
    Serial.printf("DS3231: OK, time=%s\n", formatTimestamp(now.unixtime()).c_str());
    // Check if RTC lost power
    if (rtc.lostPower()) {
      Serial.println("DS3231: WARNING - RTC lost power, time may be wrong!");
    }
  } else {
    rtcPresent = false;
    Serial.println("DS3231: NOT FOUND (check I2C wiring: SDA=21, SCL=22)");
  }
#endif

  // SD Card
#if USE_SD_CARD
  initSdCard();
#endif

  // Battery
#if USE_BATTERY_ADC
  analogReadResolution(12);
  analogSetPinAttenuation(BATT_ADC_PIN, ADC_11db);
  readBattery();
  Serial.printf("Battery: %.2fV\n", batteryVoltage);
#endif
}

// ============================================================================
// WEB SERVER - API ENDPOINTS
// ============================================================================

// /api/status - Current readings + system info
void handleApiStatus() {
  String json = "{";
  json += "\"timestamp\":\"" + formatTimestamp(lastResult.timestamp) + "\",";
  json += "\"uptime_s\":" + String(millis()/1000) + ",";
  json += "\"free_heap\":" + String(ESP.getFreeHeap()) + ",";
  json += "\"min_free_heap\":" + String(freeHeapMin) + ",";
  json += "\"pipeline_runs\":" + String(pipelineRuns) + ",";
  json += "\"pipeline_errors\":" + String(pipelineErrors) + ",";
  json += "\"last_pipeline_ms\":" + String(lastPipelineMs) + ",";

  // Sensors
  json += "\"ld2413\":{\"present\":" + String(ld2413Present ? "true" : "false") + ",";
  json += "\"last_distance_m\":" + (ld2413Present && !isnan(lastDistanceM) ? String(lastDistanceM,3) : "null") + ",";
  json += "\"last_update_ms_ago\":" + String(millis() - lastDistanceMs) + ",";
  json += "\"good_frames\":" + String(ldGoodFrames) + ",";
  json += "\"bad_frames\":" + String(ldBadFrames) + "},";

  json += "\"doppler\":{\"samples\":" + String(dopplerTotal) + ",";
  int ringPct = (int)(dopplerTotal * 100 / RING_SIZE); if (ringPct > 100) ringPct = 100;
  json += "\"ring_usage_pct\":" + String(ringPct) + "},";

#if USE_DS3231
  json += "\"rtc\":{\"present\":" + String(rtcPresent ? "true" : "false") + ",";
  if (rtcPresent) {
    DateTime now = rtc.now();
    json += "\"time\":\"" + formatTimestamp(now.unixtime()) + "\"";
  }
  json += "},";
#endif

#if USE_SD_CARD
  json += "\"sd\":{\"present\":" + String(sdPresent ? "true" : "false") + ",";
  if (sdPresent) {
    json += "\"size_mb\":" + String(SD.cardSize()/1e6,1) + ",";
    json += "\"used_mb\":" + String(SD.usedBytes()/1e6,1) + ",";
    json += "\"log_file\":\"" + String(logFileName) + "\"";
  }
  json += "},";
#endif

#if USE_BATTERY_ADC
  readBattery();
  json += "\"battery_v\":" + String(batteryVoltage,2) + ",";
#endif

  // Latest result
  json += "\"result\":{";
  json += "\"valid\":" + String(lastResult.valid ? "true" : "false") + ",";
  json += "\"distance_m\":" + (isnan(lastResult.distance_m) ? "null" : String(lastResult.distance_m,3)) + ",";
  json += "\"stage_m\":" + (isnan(lastResult.stage_m) ? "null" : String(lastResult.stage_m,3)) + ",";
  json += "\"velocity_ms\":" + (isnan(lastResult.velocity_ms) ? "null" : String(lastResult.velocity_ms,3)) + ",";
  json += "\"centre_hz\":" + (isnan(lastResult.centre_hz) ? "null" : String(lastResult.centre_hz,1)) + ",";
  json += "\"margin_db\":" + String(lastResult.margin_db,1) + ",";
  json += "\"area_m2\":" + String(lastResult.area_m2,3) + ",";
  json += "\"discharge_m3s\":" + (isnan(lastResult.discharge_m3s) ? "null" : String(lastResult.discharge_m3s,4)) + ",";
  json += "\"flags\":\"" + String(lastResult.flags) + "\"";
  json += "}";

  // Calibration
  json += ",\"calibration\":{";
  json += "\"H_datum\":" + String(H_datum,3) + ",";
  json += "\"bed_dy\":" + String(BED_DY,3) + ",";
  json += "\"bed_n\":" + String(BED_STATIONS) + ",";
  json += "\"alpha\":" + String(ALPHA_COEFF,3) + ",";
  json += "\"beta\":" + String(BETA_COEFF,3) + ",";
  json += "\"bed_z\":[";
  for (int i = 0; i < BED_STATIONS; i++) {
    if (i) json += ",";
    json += String(bed_z[i], 3);
  }
  json += "]}";

  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// /api/spectrum - Doppler FFT for waterfall plot
void handleApiSpectrum() {
  if (dopplerTotal < DOPPLER_N) {
    server.send(503, "application/json", "{\"error\":\"not enough samples\"}");
    return;
  }

  uint32_t t = dopplerTotal;
  uint32_t s0 = t - DOPPLER_N;
  double sum = 0;
  for (int i = 0; i < DOPPLER_N; i++) {
    float v = dopplerRing[(s0 + i) & (RING_SIZE - 1)];
    sum += v;
    fftRe[i] = (v - (float)(sum / (i+1))) * hannWin[i];
    fftIm[i] = 0;
  }
  float mean = sum / DOPPLER_N;
  for (int i = 0; i < DOPPLER_N; i++) {
    float v = dopplerRing[(s0 + i) & (RING_SIZE - 1)];
    fftRe[i] = (v - mean) * hannWin[i];
    fftIm[i] = 0;
  }
  fft(fftRe, fftIm, DOPPLER_N);

  int kmax = DOPPLER_N / 2;
  String json = "{\"fs\":" + String(FS_HZ) + ",\"n\":" + String(DOPPLER_N) + ",\"bins\":[";
  for (int k = 1; k < kmax; k++) {
    if (k > 1) json += ",";
    float mag = hypotf(fftRe[k], fftIm[k]);
    float db = 20.0f * log10f(mag / (DOPPLER_N/2) / 0.5f / 2048.0f + 1e-6f);
    json += String(db, 1);
  }
  json += "]}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// /api/samples - raw ADC scope for the Live tab (last ~1024 samples = 128 ms)
void handleApiSamples() {
  if (dopplerTotal < 1) {
    server.send(503, "application/json", "{\"error\":\"no samples\"}");
    return;
  }
  const int nOut = 256;                       // decimate: 1024 samples -> 256 points
  String json;
  json.reserve(2200);
  json = "{\"fs\":" + String(FS_HZ) + ",\"n\":" + String(nOut) + ",\"s\":[";
  uint32_t t = dopplerTotal;
  uint32_t first = (t > 1024) ? t - 1024 : 0;
  for (int i = 0; i < nOut; i++) {
    uint32_t src = first + (uint32_t)i * (t - first) / nOut;
    if (i) json += ',';
    json += dopplerRing[src & (RING_SIZE - 1)];
  }
  json += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}
void handleApiLog() {
  int n = server.hasArg("n") ? server.arg("n").toInt() : 50;
  n = constrain(n, 1, MAX_LOG_ENTRIES_RAM);

  String json = "{\"entries\":[";
  int count = n < (int)ramLogCount ? n : (int)ramLogCount;
  for (int i = 0; i < count; i++) {
    int idx = (ramLogHead - count + i + MAX_LOG_ENTRIES_RAM) % MAX_LOG_ENTRIES_RAM;
    LogEntry& e = ramLog[idx];
    if (i) json += ",";
    json += "{";
    json += "\"ts\":\"" + formatTimestamp(e.ts) + "\",";
    json += "\"dist\":" + (isnan(e.dist) ? "null" : String(e.dist,3)) + ",";
    json += "\"stage\":" + (isnan(e.stage) ? "null" : String(e.stage,3)) + ",";
    json += "\"vel\":" + (isnan(e.vel) ? "null" : String(e.vel,3)) + ",";
    json += "\"hz\":" + (isnan(e.hz) ? "null" : String(e.hz,1)) + ",";
    json += "\"margin\":" + String(e.margin,1) + ",";
    json += "\"area\":" + String(e.area,3) + ",";
    json += "\"Q\":" + (isnan(e.Q) ? "null" : String(e.Q,4)) + ",";
    json += "\"flags\":\"" + String(e.flags) + "\",";
    json += "\"valid\":" + String(e.valid ? "true" : "false");
    json += "}";
  }
  json += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// /api/calibrate - Save calibration (POST JSON)
void handleApiCalibrate() {
  if (server.method() != HTTP_POST) {
    server.send(405, "text/plain", "POST required");
    return;
  }

  String body = server.arg("plain");
  // Simple JSON parse (could use ArduinoJson but keeping deps minimal)
  // Expected: {"H_datum":3.0,"bed_dy":1.0,"alpha":0.8,"beta":1.0,"bed_z":[2.0,1.0,0.5,0.8,1.5]}

  auto extractFloat = [&](const char* key, float def) -> float {
    String k = "\"" + String(key) + "\"";
    int i = body.indexOf(k);
    if (i < 0) return def;
    i = body.indexOf(':', i);
    if (i < 0) return def;
    i++;
    while (i < body.length() && (body[i]==' '||body[i]=='\t')) i++;
    return body.substring(i).toFloat();
  };

  auto extractInt = [&](const char* key, int def) -> int {
    String k = "\"" + String(key) + "\"";
    int i = body.indexOf(k);
    if (i < 0) return def;
    i = body.indexOf(':', i);
    if (i < 0) return def;
    i++;
    while (i < body.length() && (body[i]==' '||body[i]=='\t')) i++;
    return body.substring(i).toInt();
  };

  H_datum = extractFloat("H_datum", H_datum);
  BED_DY = extractFloat("bed_dy", BED_DY);
  ALPHA_COEFF = extractFloat("alpha", ALPHA_COEFF);
  BETA_COEFF = extractFloat("beta", BETA_COEFF);

  // Parse bed_z array
  int arrStart = body.indexOf("\"bed_z\"");
  if (arrStart >= 0) {
    arrStart = body.indexOf('[', arrStart);
    int arrEnd = body.indexOf(']', arrStart);
    if (arrStart >= 0 && arrEnd > arrStart) {
      String arr = body.substring(arrStart + 1, arrEnd);
      int idx = 0, pos = 0;
      while (pos < arr.length() && idx < BED_STATIONS) {
        while (pos < arr.length() && (arr[pos]==' '||arr[pos]==',')) pos++;
        if (pos >= arr.length()) break;
        int end = pos;
        while (end < arr.length() && arr[end]!=',' && arr[end]!=']') end++;
        bed_z[idx++] = arr.substring(pos, end).toFloat();
        pos = end;
      }
    }
  }

  saveCalibration();
  server.send(200, "application/json", "{\"ok\":true,\"message\":\"Calibration saved\"}");
}

// /api/set_time - Set RTC / boot_epoch (POST {"epoch":1234567890})
void handleApiSetTime() {
  if (server.method() != HTTP_POST) { server.send(405, "text/plain", "POST required"); return; }
  String body = server.arg("plain");
  int i = body.indexOf("\"epoch\"");
  if (i < 0) { server.send(400, "application/json", "{\"error\":\"epoch required\"}"); return; }
  i = body.indexOf(':', i);
  uint32_t epoch = body.substring(i+1).toInt();

  bootEpoch = epoch - (millis() / 1000);
#if USE_DS3231
  if (rtcPresent) {
    rtc.adjust(DateTime(epoch));
  }
#endif
  saveCalibration(); // boot_epoch stored in NVS
  server.send(200, "application/json", "{\"ok\":true,\"boot_epoch\":" + String(bootEpoch) + "}");
}

// /log.csv - Device CSV stream. Serves the SD log file when a card is present,
// otherwise the RAM log. (sec= parameter accepted for compatibility but unused -
// serving two sources produced duplicate rows.)
void handleCsvStream() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Content-Disposition", "attachment; filename=\"ragasa_log.csv\"");
  server.send(200, "text/csv", "");
  server.sendContent("timestamp_iso,distance_m,stage_m,velocity_ms,centre_hz,margin_db,area_m2,discharge_m3s,flags,valid\n");

#if USE_SD_CARD
  if (sdPresent) {
    File f = SD.open(logFileName, FILE_READ);
    if (f) {
      static char buf[512];
      while (f.available() && server.client().connected()) {
        size_t len = f.readBytesUntil('\n', buf, sizeof(buf)-1);
        if (len > 0) { buf[len] = 0; server.sendContent(buf); server.sendContent("\n"); }
      }
      f.close();
      server.sendContent("");
      return;
    }
  }
#endif

  // RAM log fallback (no SD card or open failed)
  for (int i = 0; i < ramLogCount; i++) {
    if (!server.client().connected()) break;
    int idx = (ramLogHead - ramLogCount + i + MAX_LOG_ENTRIES_RAM) % MAX_LOG_ENTRIES_RAM;
    LogEntry& e = ramLog[idx];
    String line = formatTimestamp(e.ts);
    line += ",";
    line += (isnan(e.dist) ? "" : String(e.dist, 3));
    line += ",";
    line += (isnan(e.stage) ? "" : String(e.stage, 3));
    line += ",";
    line += (isnan(e.vel) ? "" : String(e.vel, 3));
    line += ",";
    line += (isnan(e.hz) ? "" : String(e.hz, 1));
    line += ",";
    line += String(e.margin, 1);
    line += ",";
    line += String(e.area, 3);
    line += ",";
    line += (isnan(e.Q) ? "" : String(e.Q, 4));
    line += ",";
    line += e.flags;
    line += ",";
    line += e.valid ? "1" : "0";
    line += "\n";
    server.sendContent(line);
  }
  server.sendContent("");
}

// /x.js - the embedded xlsx_writer.js (generated by make_header.py into
// xlsx_writer.h). The page builds real .xlsx files client-side with it.
void handleXjs() {
  server.send_P(200, "application/javascript", XLSX_JS);
}

// ============================================================================
// EMBEDDED WEB UI (HTML + JS)
// ============================================================================
// This is a single-page app with: live scope, FFT, discharge gauges, calibration panel, log table
// Stored in PROGMEM to save RAM

static const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html><html><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta name="theme-color" content="#0c1626">
<title>RAGASA Station</title>
<style>
/* RAGASA theme - deep hydro blue surfaces, signal-orange accent.
   All styling is CSS (no JS animation) so the browser stays light on CPU. */
:root{
  --bg:#0c1626;          /* page plane: deep navy */
  --card:#101c30;        /* panel surface */
  --card-2:#0a1422;      /* inset surface (gauges, inputs, canvas) */
  --ink:#e8eef7;         /* primary text */
  --muted:#8fa3bd;       /* secondary text */
  --border:#1e3050;      /* hairlines */
  --blue:#338ced;        /* series 1 / links / focus */
  --blue-deep:#1b64be;
  --orange:#e76624;      /* accent: CTA buttons, spectrum, highlights */
  --orange-soft:rgba(231,102,36,.14);
  --ok:#53c556;--warn:#fbb315;--bad:#e05b5b;
  --ring:rgba(51,140,237,.45);
  --radius:10px;
}
*{box-sizing:border-box}
html{-webkit-text-size-adjust:100%}
body{margin:0;font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif;background:var(--bg);color:var(--ink)}
a{color:var(--blue)}

/* ---- Header ---- */
header{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap;
  padding:12px 16px;background:linear-gradient(180deg,#13233c,#0c1626);border-bottom:1px solid var(--border);
  position:sticky;top:0;z-index:10}
h1{font-size:17px;margin:0;font-weight:700;letter-spacing:.3px;display:flex;align-items:center;gap:8px}
h1::before{content:"";width:10px;height:10px;border-radius:3px;flex:0 0 auto;
  background:linear-gradient(135deg,var(--orange),#f2924f)}
.status{display:flex;gap:10px;align-items:center;font-size:12px;flex-wrap:wrap}
.badge{padding:3px 9px;border-radius:99px;font-size:11px;font-weight:700;letter-spacing:.4px}
.badge.ok{background:rgba(83,197,86,.15);color:var(--ok);box-shadow:inset 0 0 0 1px rgba(83,197,86,.4)}
.badge.warn{background:rgba(251,179,21,.13);color:var(--warn);box-shadow:inset 0 0 0 1px rgba(251,179,21,.4)}
.badge.bad{background:rgba(224,91,91,.14);color:var(--bad);box-shadow:inset 0 0 0 1px rgba(224,91,91,.4)}
.small{font-size:11px;color:var(--muted)}

/* ---- Layout ---- */
main{padding:14px 16px 28px;max-width:1200px;margin:0 auto}
.grid{display:grid;gap:12px;grid-template-columns:1fr}
@media(min-width:760px){.grid{grid-template-columns:1fr 1fr}}
@media(min-width:1100px){.grid{grid-template-columns:1.25fr 1fr}}
.card{background:var(--card);border:1px solid var(--border);border-radius:var(--radius);padding:14px}
.card h2{margin:0 0 10px;font-size:12px;font-weight:700;color:var(--muted);
  text-transform:uppercase;letter-spacing:.8px;display:flex;align-items:center;gap:7px}
.card h2::before{content:"";width:3px;height:12px;border-radius:2px;background:var(--orange);flex:0 0 auto}

/* ---- Charts ---- */
canvas{width:100%;height:180px;background:var(--card-2);display:block;border:1px solid var(--border);border-radius:8px}

/* ---- Gauge tiles ---- */
.gauges{display:grid;grid-template-columns:repeat(auto-fit,minmax(132px,1fr));gap:8px}
.gauge{background:var(--card-2);border:1px solid var(--border);border-radius:8px;padding:10px 12px;text-align:center}
.gauge .val{font-size:27px;font-weight:700;line-height:1.15;color:var(--ink)} /* proportional figures at display size */
.gauge .unit{font-size:11px;color:var(--blue);text-transform:uppercase;letter-spacing:.5px;margin-top:1px}
.gauge .label{font-size:11px;color:var(--muted);margin-top:3px}

/* ---- Tables ---- */
table{width:100%;border-collapse:collapse;font-size:12px}
th,td{padding:6px 8px;text-align:right;border-bottom:1px solid var(--border);font-variant-numeric:tabular-nums}
th{text-align:left;color:var(--muted);font-weight:600;position:sticky;top:0}
tbody tr:hover td{background:rgba(51,140,237,.07)}
.flags{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:11px}
.flags.ok{color:var(--ok)}.flags.warn{color:var(--warn)}.flags.bad{color:var(--bad)}

/* ---- Tabs ---- */
.tab-bar{display:flex;gap:6px;margin-bottom:14px;flex-wrap:wrap}
.tab{background:transparent;border:1px solid var(--border);color:var(--muted);padding:8px 14px;
  border-radius:99px;cursor:pointer;font-size:13px;font-weight:600;transition:color .15s,border-color .15s,background .15s}
.tab:hover{color:var(--ink);border-color:var(--blue-deep)}
.tab.active{background:var(--blue);border-color:var(--blue);color:#fff}
.tab-panel{display:none}.tab-panel.active{display:block}

/* ---- Forms ---- */
input,select{background:var(--card-2);border:1px solid var(--border);color:var(--ink);padding:8px 10px;
  border-radius:7px;font-size:13px;min-width:0}
input:focus-visible,select:focus-visible{outline:none;border-color:var(--blue);box-shadow:0 0 0 3px var(--ring)}
input[type=number]{width:104px}
label{display:flex;align-items:center;gap:8px;font-size:13px;cursor:pointer}
.btn{background:var(--orange);color:#fff;border:0;padding:10px 16px;border-radius:8px;font-size:13px;
  font-weight:700;cursor:pointer;text-decoration:none;display:inline-block;transition:filter .15s}
.btn:hover{filter:brightness(1.08)}
.btn:disabled{background:#22344f;color:#5f7593;cursor:not-allowed;filter:none}
.btn.warn{background:var(--warn);color:#0b0b0b}.btn.bad{background:var(--bad)}
.row{display:flex;gap:12px;flex-wrap:wrap;margin:8px 0}
.row > *{flex:1;min-width:140px}
@media(max-width:480px){.row > *{flex:1 1 100%}.gauge .val{font-size:24px}}
</style>
</head><body>
<header>
  <h1>RAGASA Station</h1>
  <div class="status" id="hdrStatus">
    <span class="badge" id="sysBadge">BOOT</span>
    <span id="sysTime" class="small"></span>
    <span id="batt" class="small"></span>
  </div>
</header>
<main>
  <div class="tab-bar">
    <button class="tab active" onclick="showTab('live',this)">Live</button>
    <button class="tab" onclick="showTab('history',this)">History</button>
    <button class="tab" onclick="showTab('calib',this)">Calibration</button>
    <button class="tab" onclick="showTab('system',this)">System</button>
  </div>

  <div id="tab-live" class="tab-panel active">
    <div class="grid">
      <div class="card">
        <h2>Doppler Scope (IF Signal)</h2>
        <canvas id="scope"></canvas>
      </div>
      <div class="card">
        <h2>Spectrum (FFT)</h2>
        <canvas id="spectrum"></canvas>
      </div>
      <div class="card">
        <h2>Discharge</h2>
        <div class="gauges">
          <div class="gauge"><div class="val" id="gQ">--</div><div class="unit">m³/s</div><div class="label">Discharge Q</div></div>
          <div class="gauge"><div class="val" id="gv">--</div><div class="unit">m/s</div><div class="label">Velocity v</div></div>
          <div class="gauge"><div class="val" id="gh">--</div><div class="unit">m</div><div class="label">Stage h</div></div>
          <div class="gauge"><div class="val" id="gA">--</div><div class="unit">m²</div><div class="label">Area A</div></div>
        </div>
        <div class="row" style="margin-top:12px">
          <div class="gauge"><div class="val" id="gfc">--</div><div class="unit">Hz</div><div class="label">Centroid</div></div>
          <div class="gauge"><div class="val" id="gmargin">--</div><div class="unit">dB</div><div class="label">Margin</div></div>
          <div class="gauge"><div class="val" id="gdist">--</div><div class="unit">m</div><div class="label">Distance</div></div>
          <div class="gauge"><div class="val" id="gflags">--</div><div class="unit"></div><div class="label">Flags</div></div>
        </div>
      </div>
    </div>
  </div>

  <div id="tab-history" class="tab-panel">
    <div class="card">
      <h2>Recent Measurements</h2>
      <div style="overflow-x:auto">
        <table id="logTable"><thead><tr>
          <th>Time (UTC)</th><th>Dist (m)</th><th>Stage (m)</th><th>Vel (m/s)</th><th>fc (Hz)</th><th>Margin (dB)</th>
          <th>Area (m²)</th><th>Q (m³/s)</th><th>Flags</th><th>Valid</th>
        </tr></thead><tbody></tbody></table>
      </div>
      <div class="row" style="margin-top:12px">
        <a class="btn" href="/log.csv" download>Download CSV (device)</a>
        <button class="btn" onclick="downloadXlsx()">Download XLSX (RAM log)</button>
        <button class="btn" onclick="refreshLog()">Refresh</button>
      </div>
    </div>
  </div>

  <div id="tab-calib" class="tab-panel">
    <div class="card">
      <h2>Site Calibration</h2>
      <p class="small">Measure and enter values once during installation. Persisted to NVS (survives reboot).</p>
      <div class="row">
        <div><label>H_datum (m, site datum): <input type="number" step="0.001" id="cHdatum"></label></div>
        <div><label>Bed station spacing dy (m): <input type="number" step="0.001" id="cDy"></label></div>
        <div><label>Alpha (velocity coeff): <input type="number" step="0.01" id="cAlpha"></label></div>
        <div><label>Beta (footprint factor): <input type="number" step="0.01" id="cBeta"></label></div>
      </div>
      <h3 style="margin:16px 0 8px">Bed Elevations z_i (m, site datum)</h3>
      <div id="bedInputs" class="row"></div>
      <div class="row">
        <button class="btn" onclick="saveCalib()">Save Calibration</button>
        <button class="btn warn" onclick="loadCalib()">Reload from Device</button>
      </div>
      <p class="small" id="calibMsg"></p>
    </div>
  </div>

  <div id="tab-system" class="tab-panel">
    <div class="grid">
      <div class="card">
        <h2>Sensor Status</h2>
        <table id="sensorTable"><thead><tr><th>Sensor</th><th>Status</th><th>Details</th></tr></thead><tbody></tbody></table>
      </div>
      <div class="card">
        <h2>System Info</h2>
        <table id="sysTable"><thead><tr><th>Parameter</th><th>Value</th></tr></thead><tbody></tbody></table>
      </div>
      <div class="card">
        <h2>Time Sync</h2>
        <div class="row">
          <div><label>Unix Epoch: <input type="number" id="setEpoch" style="width:160px"></label></div>
          <div><button class="btn" onclick="setTime()">Set Time</button></div>
        </div>
        <p class="small">Enter current Unix timestamp (seconds since 1970-01-01 UTC).<br>If DS3231 present, it will also update the RTC.</p>
        <p class="small" id="timeMsg"></p>
      </div>
    </div>
  </div>
</main>

<script src="/x.js"></script>
<script>
const $=id=>document.getElementById(id);
let scopeCtx, specCtx, scopeData=null, spectrumData=null;
let lastStatus={}, logData=[];

function showTab(name,btn){
  document.querySelectorAll('.tab').forEach(t=>t.classList.toggle('active',t===btn));
  document.querySelectorAll('.tab-panel').forEach(p=>p.classList.toggle('active',p.id==='tab-'+name));
  if(name==='live') startLive();
  if(name==='history') refreshLog();
  if(name==='calib') loadCalib();
  if(name==='system') refreshSystem();
}

function startLive(){
  if(scopeCtx) return;
  scopeCtx=$('scope').getContext('2d'); specCtx=$('spectrum').getContext('2d');
  fitCanvases(); window.addEventListener('resize',fitCanvases);
  pollStatus(); pollSpectrum(); pollScope();
}
function fitCanvases(){
  ['scope','spectrum'].forEach(id=>{const c=$(id);
    const w=c.clientWidth*devicePixelRatio,h=c.clientHeight*devicePixelRatio;
    if(c.width!==w||c.height!==h){c.width=w;c.height=h;}   // resize only when the CSS size changed
  });
}

async function pollStatus(){
  try{
    const r=await fetch('/api/status',{cache:'no-store'});
    const j=await r.json(); lastStatus=j; updateUI(j);
  }catch(e){console.log(e);}
  setTimeout(pollStatus,1000);
}

async function pollSpectrum(){
  try{
    const r=await fetch('/api/spectrum',{cache:'no-store'});
    const j=await r.json(); spectrumData=j;   // drawn on the next drawScope() tick
  }catch(e){}
  setTimeout(pollSpectrum,500);
}

async function pollScope(){
  try{
    const r=await fetch('/api/samples',{cache:'no-store'});
    if(r.ok){ const j=await r.json(); scopeData=j; drawScope(); }
  }catch(e){}
  setTimeout(pollScope,500);
}

function updateUI(j){
  // Header
  $('sysBadge').textContent=j.result.valid?'LIVE':(j.ld2413.present||j.doppler.samples>0?'PARTIAL':'NO DATA');
  $('sysBadge').className='badge '+(j.result.valid?'ok':(j.ld2413.present||j.doppler.samples>0?'warn':'bad'));
  $('sysTime').textContent=j.timestamp;
  if(j.battery_v!==undefined)$('batt').textContent='Batt: '+j.battery_v.toFixed(2)+'V';

  // Gauges
  const r=j.result;
  $('gQ').textContent=r.valid&&r.discharge_m3s!==null?r.discharge_m3s.toFixed(4):'--';
  $('gv').textContent=r.velocity_ms!==null?r.velocity_ms.toFixed(3):'--';
  $('gh').textContent=r.stage_m!==null?r.stage_m.toFixed(3):'--';
  $('gA').textContent=r.area_m2.toFixed(3);
  $('gfc').textContent=r.centre_hz!==null?r.centre_hz.toFixed(1):'--';
  $('gmargin').textContent=r.margin_db.toFixed(1);
  $('gdist').textContent=r.distance_m!==null?r.distance_m.toFixed(3):'--';
  $('gflags').textContent=r.flags;
  $('gflags').className='val flags '+(r.flags==='OK'?'ok':(r.flags.includes('L')||r.flags.includes('N')||r.flags.includes('M')?'warn':'bad'));
  $('gflags').style.color=r.flags==='OK'?'var(--ok)':(r.flags.includes('L')||r.flags.includes('N')||r.flags.includes('M')?'var(--warn)':'var(--bad)');

  if(scopeCtx) drawScope();   // single canvas tick: scope + spectrum together
}

function drawScope(){
  const c=$('scope'), ctx=scopeCtx;
  if(spectrumData) drawSpectrum(spectrumData);   // one shared redraw tick (500 ms)
  if(!ctx||!scopeData||!scopeData.s||!scopeData.s.length) {
    if(!ctx) return;
    ctx.clearRect(0,0,c.width,c.height);
    ctx.fillStyle='#8fa3bd'; ctx.font='13px system-ui'; ctx.textAlign='center';
    ctx.fillText(scopeData?'no samples':'waiting for samples…',c.width/2,c.height/2);
    return;
  }
  const s=scopeData.s, W=c.width, H=c.height;
  ctx.clearRect(0,0,W,H);
  // grid: solid hairlines, recessive (never dashed)
  ctx.strokeStyle='#1e3050'; ctx.lineWidth=1; ctx.beginPath();
  for(let y=1;y<4;y++){const gy=(H*y/4)|0;ctx.moveTo(0,gy+.5);ctx.lineTo(W,gy+.5);}
  ctx.stroke();
  // zero/midline, one step brighter
  ctx.strokeStyle='#2a4370'; ctx.beginPath(); ctx.moveTo(0,H/2+.5); ctx.lineTo(W,H/2+.5); ctx.stroke();
  ctx.strokeStyle='#338ced'; ctx.lineWidth=2; ctx.lineJoin='round'; ctx.lineCap='round'; ctx.beginPath();
  let mn=Math.min(...s), mx=Math.max(...s);
  if(mx-mn<8){mn=mx-8;}                       // avoid flat-line division blowup
  for(let i=0;i<s.length;i++){
    const px=i*W/s.length, py=H-(s[i]-mn)/(mx-mn)*H;
    i?ctx.lineTo(px,py):ctx.moveTo(px,py);
  }
  ctx.stroke();
  ctx.fillStyle='#8fa3bd'; ctx.font='11px system-ui'; ctx.textAlign='left';
  ctx.fillText('ADC '+mn+'–'+mx+' counts',6,14);
}

function drawSpectrum(j){
  const c=$('spectrum'), ctx=specCtx;
  if(!ctx) return;
  const W=c.width, H=c.height;
  ctx.clearRect(0,0,W,H);
  const bins=j.bins, n=bins.length;
  if(n===0) return;
  const fs=j.fs, hzPerBin=fs/j.n;
  const fmax=Math.min(3000,fs/2), kmax=Math.floor(fmax/hzPerBin);
  const step=W/kmax;
  // grid first: hairline verticals every 500 Hz, horizontals every 20 dB
  ctx.strokeStyle='#1e3050'; ctx.lineWidth=1;
  for(let f=0;f<=fmax;f+=500){
    const px=(f/hzPerBin)*step; ctx.beginPath(); ctx.moveTo(px,0); ctx.lineTo(px,H); ctx.stroke();
  }
  for(let db=-100;db<=0;db+=20){
    const py=H*(1-(db+100)/100); ctx.beginPath(); ctx.moveTo(0,py); ctx.lineTo(W,py); ctx.stroke();
  }
  // 2 dB floor line
  ctx.strokeStyle='#2a4370'; ctx.beginPath(); ctx.moveTo(0,H+0.5); ctx.lineTo(W,H+0.5); ctx.stroke();
  ctx.strokeStyle='#e76624'; ctx.lineWidth=2; ctx.lineJoin='round'; ctx.lineCap='round'; ctx.beginPath();
  for(let k=1;k<kmax;k++){
    const db=Math.max(-100,bins[k]);
    const px=k*step, py=H*(1-(db+100)/100);
    k>1?ctx.lineTo(px,py):ctx.moveTo(px,py);
  }
  ctx.stroke();
  // axis tick labels in text ink, never in the series color
  ctx.fillStyle='#8fa3bd'; ctx.font='10px system-ui'; ctx.textAlign='left';
  for(let f=0;f<=fmax;f+=1000){
    const px=(f/hzPerBin)*step; ctx.fillText(f+' Hz',px+3,H-4);
  }
}

async function refreshLog(){
  try{
    const r=await fetch('/api/log?n=200',{cache:'no-store'});
    const j=await r.json(); logData=j.entries; renderLog();
  }catch(e){}
}
function fmt(e,v,d){ return v===null||v===undefined||Number.isNaN(v)?'':v.toFixed(d); }
function renderLog(){
  const tb=$('#logTable tbody'); tb.innerHTML='';
  for(const e of logData){
    const tr=document.createElement('tr');
    tr.innerHTML=`<td>${e.ts}</td><td>${fmt(e,e.dist,3)}</td><td>${fmt(e,e.stage,3)}</td><td>${fmt(e,e.vel,3)}</td>
      <td>${fmt(e,e.hz,1)}</td><td>${e.margin.toFixed(1)}</td><td>${e.area.toFixed(3)}</td>
      <td>${fmt(e,e.Q,4)}</td><td class="flags ${e.flags==='OK'?'ok':(e.flags?'warn':'')}">${e.flags}</td>
      <td>${e.valid?'OK':'—'}</td>`;
    tb.appendChild(tr);
  }
}

// Real .xlsx built in the browser by the embedded xlsx_writer.js (served at /x.js).
// The AP has no internet, so this dependency-free writer replaces any CDN library.
async function downloadXlsx(){
  const btn=event&&event.target; if(btn){btn.disabled=true;btn.textContent='Building…';}
  try{
    const csv=await (await fetch('/log.csv',{cache:'no-store'})).text();
    const rows=RagasaExport.csvToRows(csv);
    const bytes=RagasaExport.makeXlsx(rows,'RAGASA');
    RagasaExport.download(bytes,'ragasa_data.xlsx',
      'application/vnd.openxmlformats-officedocument.spreadsheetml.sheet');
  }catch(e){alert('XLSX export failed: '+e);}
  if(btn){btn.disabled=false;btn.textContent='Download XLSX (RAM log)';}
}

async function loadCalib(){
  try{
    const r=await fetch('/api/status',{cache:'no-store'});
    const j=await r.json();
    $('cHdatum').value=j.calibration.H_datum.toFixed(3);
    $('cDy').value=j.calibration.bed_dy.toFixed(3);
    $('cAlpha').value=j.calibration.alpha.toFixed(3);
    $('cBeta').value=j.calibration.beta.toFixed(3);
    const bed=j.calibration.bed_z;
    let html=''; for(let i=0;i<bed.length;i++){html+=`<div><label>z[${i}]: <input type="number" step="0.001" class="bedZ" value="${bed[i].toFixed(3)}"></label></div>`;}
    $('bedInputs').innerHTML=html;
    $('calibMsg').textContent='';
  }catch(e){}
}

async function saveCalib(){
  const bed=[]; document.querySelectorAll('.bedZ').forEach(inp=>bed.push(parseFloat(inp.value)));
  const body=JSON.stringify({
    H_datum:parseFloat($('cHdatum').value),
    bed_dy:parseFloat($('cDy').value),
    alpha:parseFloat($('cAlpha').value),
    beta:parseFloat($('cBeta').value),
    bed_z:bed
  });
  try{
    const r=await fetch('/api/calibrate',{method:'POST',headers:{'Content-Type':'application/json'},body});
    const j=await r.json();
    $('calibMsg').textContent=j.ok?'Saved successfully':('Error: '+j.message);
    $('calibMsg').style.color=j.ok?'var(--ok)':'var(--bad)';
    loadCalib();
  }catch(e){$('calibMsg').textContent='Error: '+e; $('calibMsg').style.color='var(--bad)';}
}

async function refreshSystem(){
  try{
    const r=await fetch('/api/status',{cache:'no-store'});
    const j=await r.json();
    // Sensor table
    let html='';
    html+=`<tr><td>LD2413 (Level)</td><td><span class="badge ${j.ld2413.present?'ok':'bad'}">${j.ld2413.present?'OK':'MISSING'}</span></td><td>${j.ld2413.present?'Dist: '+(j.ld2413.last_distance_m||'?')+'m, Frames: '+j.ld2413.good_frames:'Check wiring: OT1->GPIO18, RX->GPIO17, 3.3V/GND'}</td></tr>`;
    html+=`<tr><td>CDM324 (Doppler)</td><td><span class="badge ${j.doppler.samples>1000?'ok':'bad'}">${j.doppler.samples>1000?'OK':'NO SIGNAL'}</span></td><td>Samples: ${j.doppler.samples}, Ring: ${j.doppler.ring_usage_pct}%</td></tr>`;
    if(j.rtc!==undefined){html+=`<tr><td>DS3231 RTC</td><td><span class="badge ${j.rtc.present?'ok':'bad'}">${j.rtc.present?'OK':'MISSING'}</span></td><td>${j.rtc.present?(j.rtc.time||'?'):'Check I2C: SDA=21, SCL=22'}</td></tr>`;}
    if(j.sd!==undefined){html+=`<tr><td>SD Card</td><td><span class="badge ${j.sd.present?'ok':'bad'}">${j.sd.present?'OK':'MISSING'}</span></td><td>${j.sd.present?'Size: '+j.sd.size_mb+'MB, Log: '+j.sd.log_file:'Check SPI wiring'}</td></tr>`;}
    $('sensorTable tbody').innerHTML=html;
    // System table
    html='';
    html+=`<tr><td>Uptime</td><td>${(j.uptime_s/3600).toFixed(1)} h</td></tr>`;
    html+=`<tr><td>Free Heap</td><td>${(j.free_heap/1024).toFixed(0)} KB (min ${(j.min_free_heap/1024).toFixed(0)} KB)</td></tr>`;
    html+=`<tr><td>Pipeline Runs</td><td>${j.pipeline_runs} (errors: ${j.pipeline_errors})</td></tr>`;
    html+=`<tr><td>Last Pipeline</td><td>${j.last_pipeline_ms?((Date.now()-j.last_pipeline_ms)/1000).toFixed(0)+'s ago':'never'}</td></tr>`;
    if(j.battery_v!==undefined) html+=`<tr><td>Battery</td><td>${j.battery_v.toFixed(2)} V</td></tr>`;
    $('sysTable tbody').innerHTML=html;
  }catch(e){}
}

async function setTime(){
  const epoch=parseInt($('setEpoch').value);
  if(!epoch||epoch<1e9){$('timeMsg').textContent='Invalid epoch';$('timeMsg').style.color='var(--bad)';return;}
  try{
    const r=await fetch('/api/set_time',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({epoch})});
    const j=await r.json();
    $('timeMsg').textContent=j.ok?'Time set: '+new Date(epoch*1000).toISOString():'Error';
    $('timeMsg').style.color=j.ok?'var(--ok)':'var(--bad)';
    refreshSystem();
  }catch(e){$('timeMsg').textContent='Error: '+e;$('timeMsg').style.color='var(--bad)';}
}

// Initial load
showTab('live');
</script>
</body></html>)HTML";

// ============================================================================
// WEB SERVER ROUTES
// ============================================================================
void setupWebServer() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });
  server.on("/api/status", HTTP_GET, handleApiStatus);
  server.on("/api/spectrum", HTTP_GET, handleApiSpectrum);
  server.on("/api/samples", HTTP_GET, handleApiSamples);
  server.on("/api/log", HTTP_GET, handleApiLog);
  server.on("/api/calibrate", HTTP_POST, handleApiCalibrate);
  server.on("/api/set_time", HTTP_POST, handleApiSetTime);
  server.on("/log.csv", HTTP_GET, handleCsvStream);
  server.on("/x.js", HTTP_GET, handleXjs);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
  Serial.println("Web server started");
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== RAGASA Station Boot ===");
  bootTime = millis();

  // ADC setup - MUST happen before the sampler timer starts
  analogReadResolution(12);
  analogSetPinAttenuation(CDM324_ADC_PIN, ADC_11db);

  // FFT tables
  for (int i = 0; i < DOPPLER_N; i++) hannWin[i] = 0.5f - 0.5f * cosf(2 * PI * i / (DOPPLER_N - 1));
  for (int k = 0; k < DOPPLER_N/2; k++) {
    cosTable[k] = cosf(-2 * PI * k / DOPPLER_N);
    sinTable[k] = sinf(-2 * PI * k / DOPPLER_N);
  }

  // LD2413 UART
  Serial1.setRxBufferSize(512);
  Serial1.begin(LD2413_BAUD, SERIAL_8N1, LD2413_RX, LD2413_TX);

  // Load calibration from NVS
  loadCalibration();

  // WiFi AP
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 2); // ch 6, hidden=0, max 2 clients
  WiFi.setSleep(false);
  Serial.printf("AP \"%s\" IP %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("mDNS: http://%s.local\n", HOSTNAME);
  }

  // Detect sensors (RTC, SD, battery init happen here - all before the
  // high-rate sampler makes the ADC busy)
  detectSensors();

  // Start web server
  setupWebServer();

  // Start Doppler sampler task + 8 kHz timer LAST so it never races
  // RTC/SD setup on the ADC
#if SOC_CPU_CORES_NUM > 1
  xTaskCreatePinnedToCore(samplerTask, "doppler", 4096, nullptr, configMAX_PRIORITIES - 2, &samplerHandle, 1);
#else
  xTaskCreate(samplerTask, "doppler", 4096, nullptr, configMAX_PRIORITIES - 2, &samplerHandle);
#endif
  tmr = timerBegin(1000000); // 1 MHz
  timerAttachInterrupt(tmr, &onTimer);
  timerAlarm(tmr, 1000000 / FS_HZ, true, 0);

  Serial.println("=== Setup Complete ===");
  Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
}

void loop() {
  uint32_t now = millis();

  // Web server
  server.handleClient();

  // Pump LD2413
  pumpLd();

  // Battery monitor
  readBattery();

  // Run pipeline periodically
  if (now - lastPipelineMs >= MEASUREMENT_INTERVAL_MS) {
    runPipeline();
  }

  // Serial console: print status every 30s
  static uint32_t lastPrint = 0;
  if (now - lastPrint >= 30000) {
    lastPrint = now;
    Serial.printf("--- %s | Heap:%dk | Runs:%lu Err:%lu | LD:%s(%lu/%lu) | Batt:%.2fV ---\n",
                  formatTimestamp(getTimestamp()).c_str(),
                  ESP.getFreeHeap()/1024, pipelineRuns, pipelineErrors,
                  ld2413Present?"OK":"--", ldGoodFrames, ldBadFrames, batteryVoltage);
  }

  // SD flush
#if USE_SD_CARD
  if (sdPresent && logFile && now - lastSdFlush > SD_FLUSH_INTERVAL_MS) {
    logFile.flush();
    lastSdFlush = now;
  }
#endif

  delay(1);
}