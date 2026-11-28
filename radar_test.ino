/*
 * RaGaSa - Radar-based Gauging and Surface-velocity Acquisition System
 * Bachelor's Thesis - Technological University of the Philippines - Visayas
 *
 * ESP32-S3 Dual-Core FreeRTOS Architecture:
 *   Core 0: Network Stack (WiFi AP, mDNS, BLE, AsyncWebServer, DNSServer)
 *   Core 1: Real-time Signal Processing (I2S ADC-DMA @ 16.384kHz, 256-point FFT,
 *           HLK-LD2413 UART parser, MicroSD SPI logging)
 *
 * Hardware:
 *   - HLK-LD2413 24GHz FMCW Radar (Water Level) -> UART1 (GPIO6/GPIO7)
 *   - CDM324 24.125GHz CW Doppler Radar (Surface Velocity) -> ADC1_CH3 (GPIO4) via I2S
 *   - MicroSD Card -> SPI (GPIO10/11/12/13)
 *   - BLE Auto-wake: Connect to "LD2413-Radar" to enable WiFi AP
 *   - Open AP (no password), Captive Portal -> http://radardaq.local
 */

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>
#include <SPI.h>
#include <SD.h>
#include <driver/i2s.h>
#include <driver/adc.h>
#include <esp_adc/adc_continuous.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <arduinoFFT.h>

// ============================================================
// CONFIGURATION & PIN DEFINITIONS
// ============================================================

// HLK-LD2413 UART
#define RADAR_RX        6
#define RADAR_TX        7
#define RADAR_BAUD      115200

// CDM324 Doppler ADC (ADC Continuous Mode)
#define CDM324_ADC_CH   ADC_CHANNEL_3   // GPIO4 = ADC1_CH3
#define ADC_UNIT        ADC_UNIT_1
#define ADC_ATTEN       ADC_ATTEN_DB_12  // 0-3.3V range
#define ADC_SAMPLE_RATE 16384            // 16.384 kHz
#define FFT_SIZE        128              // Reduced for no-PSRAM (was 256)
#define ADC_DMA_BUF_COUNT 2              // Reduced for no-PSRAM (was 4)
#define ADC_DMA_BUF_LEN   FFT_SIZE

// MicroSD SPI
#define SD_CS           10
#define SD_MOSI         11
#define SD_SCK          12
#define SD_MISO         13

// Network
#define AP_SSID         "LD2413-Radar"
#define AP_PASS         ""              // Open network (no password)
#define MDNS_NAME       "radardaq"      // http://radardaq.local
#define DNS_PORT        53
#define HTTP_PORT       80

// BLE
#define BLE_DEVICE_NAME "LD2413-Radar"
#define BLE_SERVICE_UUID "12345678-1234-1234-1234-123456789abc"
#define BLE_CHAR_UUID   "12345678-1234-1234-1234-123456789abd"

// Physics Constants
const float SPEED_OF_LIGHT     = 299792458.0f;
const float RADAR_FREQ         = 24.125e9f;  // 24.125 GHz
const float INCIDENCE_ANGLE_DEG = 45.0f;
const float INCIDENCE_ANGLE_RAD = INCIDENCE_ANGLE_DEG * PI / 180.0f;
const float VEL_SCALE          = SPEED_OF_LIGHT / (2.0f * RADAR_FREQ * sin(INCIDENCE_ANGLE_RAD)); // ~0.00875 m/s per Hz

// Discharge Computation
const float ALPHA_COEFF = 0.80f;  // Surface-to-mean velocity coefficient
const float BETA_COEFF  = 1.00f;  // Footprint factor (float-run calibrated)

// Battery/Solar Monitoring (ADC1_CH2 = GPIO3, ADC1_CH4 = GPIO5)
// GPIO1/2 are USB CDC - CANNOT use for ADC
// Voltage divider for battery (max 8.4V 2S LiFePO4): R1=100k, R2=47k → 8.4V * 47/(100+47) = 2.68V < 3.3V
#define BATT_ADC_CH     ADC_CHANNEL_2   // GPIO3
#define SOLAR_ADC_CH    ADC_CHANNEL_4   // GPIO5
const float BATT_DIVIDER_RATIO = (100.0f + 47.0f) / 47.0f;  // 3.128
const float SOLAR_DIVIDER_RATIO = (100.0f + 47.0f) / 47.0f; // 3.128 (same divider)

// Spectrum Validity Thresholds
const float MIN_PEAK_MAG_DB = -60.0f;  // Minimum peak magnitude for valid spectrum
const float MIN_PEAK_FREQ_HZ = 10.0f;   // Ignore near-DC
const float MAX_PEAK_FREQ_HZ = 4000.0f; // Nyquist/2

// Hybrid Logging Intervals
const uint32_t LOG_INTERVAL_BASE_MS = 1000;    // 1 Hz normal
const uint32_t LOG_INTERVAL_FAST_MS  = 200;    // 5 Hz during events
const float LEVEL_CHANGE_THRESHOLD_MM = 50.0;  // mm/s rate of change
const float VEL_CHANGE_THRESHOLD_MS  = 0.15;   // m/s rate of change

// Cross-section survey points (elevation mm, offset mm from left bank)
struct XSPoint { float elev_mm; float offset_mm; };
XSPoint crossSection[] = {
  {0, 0}, {100, 500}, {200, 1000}, {300, 1500}, {400, 2000},
  {500, 2500}, {600, 3000}, {500, 3500}, {400, 4000}, {300, 4500},
  {200, 5000}, {100, 5500}, {0, 6000}
};
const int XS_COUNT = sizeof(crossSection) / sizeof(XSPoint);

// AP Timeout
const uint32_t AP_TIMEOUT_MS = 5 * 60 * 1000;  // 5 minutes

// ============================================================
// GLOBAL STATE
// ============================================================

// Network
AsyncWebServer server(HTTP_PORT);
DNSServer dnsServer;
bool apActive = false;
uint32_t lastClientActivity = 0;

// BLE
BLEServer* bleServer = nullptr;
BLECharacteristic* bleChar = nullptr;
bool bleConnected = false;
bool apStarting = false;

// HLK-LD2413 Parser
enum { S_HUNT, S_LEN, S_PAY, S_END };
uint8_t radarState = S_HUNT, radarKind = 0;
uint8_t radarHdr[4] = {0};
uint8_t radarLenBytes[2] = {0}; uint8_t radarLenIdx = 0;
uint16_t radarPayloadLen = 0, radarPayloadGot = 0;
uint8_t radarPayload[64] = {0};
uint8_t radarEndBytes[4] = {0}; uint8_t radarEndIdx = 0;

static const uint8_t HDR_DATA[4] = {0xF4, 0xF3, 0xF2, 0xF1};
static const uint8_t END_DATA[4] = {0xF8, 0xF7, 0xF6, 0xF5};
static const uint8_t HDR_CMD[4]  = {0xFD, 0xFC, 0xFB, 0xFA};
static const uint8_t END_CMD[4]  = {0x04, 0x03, 0x02, 0x01};

bool match4(const uint8_t* a, const uint8_t* b) {
  return a[0]==b[0] && a[1]==b[1] && a[2]==b[2] && a[3]==b[3];
}

// Sensor Data
float sensorHeightMm = 0.0f;
float currentDistance = 0.0f;
float currentLevel = 0.0f;
float currentVelocity = 0.0f;
float currentDischarge = 0.0f;
uint32_t lastLogTime = 0;
uint32_t frameCount = 0, badFrameCount = 0;

// FFT / ADC
float fftInput[FFT_SIZE] = {0};
float fftOutput[FFT_SIZE] = {0};
ArduinoFFT<float> FFT = ArduinoFFT<float>(fftInput, fftOutput, FFT_SIZE, ADC_SAMPLE_RATE);
TaskHandle_t fftTaskHandle = nullptr;
SemaphoreHandle_t fftDataReady = nullptr;
float peakFrequency = 0.0f;
float peakMagnitude = 0.0f;

// Spectrum Validity Tracking (Obj 3b)
uint32_t fftTotalFrames = 0;
uint32_t fftValidFrames = 0;

// Battery/Solar Monitoring (Obj 3c)
float batteryVoltage = 0.0f;
float solarVoltage = 0.0f;
adc_cali_handle_t adc_cali_handle = nullptr;

// Hybrid Logging State
uint32_t currentLogInterval = LOG_INTERVAL_BASE_MS;
float lastLevel = 0.0f;
float lastVel = 0.0f;
uint32_t lastRateCheckMs = 0;

// SD Card
bool sdReady = false;
const char* LOG_FILE = "/river_log.csv";

// Preferences
Preferences prefs;

// ============================================================
// WEB DASHBOARD (PROGMEM)
// ============================================================

const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RaGaSa - River Radar Dashboard</title>
<style>
:root{--bg:#0d1117;--card:#161b22;--text:#e6edf3;--muted:#8b949e;--blue:#58a6ff;--orange:#f78166;--grid:#30363d}
*{box-sizing:border-box;margin:0;padding:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
body{background:var(--bg);color:var(--text);min-height:100vh}
header{background:var(--card);border-bottom:1px solid var(--grid);padding:12px 16px;position:sticky;top:0;z-index:10}
header h1{font-size:1.1rem;font-weight:600;color:var(--blue);letter-spacing:.5px}
nav{display:flex;gap:8px;margin-top:8px;flex-wrap:wrap}
nav a{padding:6px 12px;background:var(--bg);border:1px solid var(--grid);border-radius:6px;color:var(--text);text-decoration:none;font-size:.85rem;transition:.15s}
nav a:hover,nav a.active{background:var(--blue);border-color:var(--blue);color:#0d1117}
main{padding:16px;max-width:1000px;margin:0 auto}
.card{background:var(--card);border:1px solid var(--grid);border-radius:10px;padding:16px;margin-bottom:16px}
.card h2{font-size:.95rem;font-weight:600;margin-bottom:12px;color:var(--blue)}
.value-row{display:flex;gap:24px;flex-wrap:wrap;margin-bottom:12px}
.value-box{flex:1;min-width:140px;background:var(--bg);border:1px solid var(--grid);border-radius:8px;padding:12px}
.value-box .label{font-size:.75rem;color:var(--muted);text-transform:uppercase;letter-spacing:.5px}
.value-box .val{font-size:1.5rem;font-weight:600;color:var(--text);margin-top:4px}
.value-box .unit{font-size:.75rem;color:var(--muted);margin-left:4px}
canvas{width:100%;height:240px;background:var(--bg);border:1px solid var(--grid);border-radius:8px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:16px}
.spectrum-bar{height:8px;background:linear-gradient(90deg,var(--blue),var(--orange));border-radius:4px;margin:2px 0;transition:width .1s}
.spectrum-container{display:flex;gap:8px;height:120px;align-items:flex-end}
.spectrum-bin{flex:1;background:linear-gradient(180deg,var(--orange),var(--blue));border-radius:2px 2px 0 0;min-height:2px;transition:height .1s}
.btn{padding:8px 16px;background:var(--blue);border:none;border-radius:6px;color:#0d1117;font-weight:600;cursor:pointer}
.btn:hover{filter:brightness(1.1)}
.btn:disabled{opacity:.5;cursor:not-allowed}
input[type=number]{width:100px;padding:8px;border:1px solid var(--grid);background:var(--bg);color:var(--text);border-radius:6px}
.log-entry{font-family:monospace;font-size:.75rem;color:var(--muted);padding:2px 8px;background:var(--bg);border-radius:4px;margin:2px 0}
#logList{max-height:300px;overflow-y:auto}
footer{text-align:center;padding:16px;color:var(--muted);font-size:.75rem}
</style>
</head>
<body>
<header>
<h1>RaGaSa - River Radar Dashboard</h1>
<nav>
<a href="/" class="active" id="navLevel">Level</a>
<a href="/velocity" id="navVel">Velocity</a>
<a href="/daq" id="navDaq">DAQ Trends</a>
<a href="/calib" id="navCalib">Calibration</a>
</nav>
</header>
<main id="app"></main>
<footer>RaGaSa v1.0 | TUP Visayas | Imbang River Monitoring</footer>
<script>
const API = '/api';
let ws = null, reconnectTimer = null;

function showPage(html) { document.getElementById('app').innerHTML = html; }
function setActiveNav(id) { document.querySelectorAll('nav a').forEach(a=>a.classList.remove('active')); document.getElementById(id).classList.add('active'); }

async function fetchStatus() {
  try { const r = await fetch(API + '/status'); return await r.json(); } catch { return null; }
}

function drawChart(canvas, data, color, yLabel) {
  const ctx = canvas.getContext('2d');
  const w = canvas.width = canvas.clientWidth;
  const h = canvas.height = 240;
  ctx.clearRect(0,0,w,h);
  if(data.length < 2) return;
  const maxD = Math.max(...data), minD = Math.min(...data);
  const range = maxD - minD || 1;
  const mid = (maxD + minD) / 2;
  const yScale = (h - 30) / (range * 1.2);
  const yZero = h - 15 - (mid - minD) * yScale;
  ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.beginPath();
  data.forEach((v,i)=>{ const x = i * w / (data.length-1); const y = h - 15 - (v - minD) * yScale; i?ctx.lineTo(x,y):ctx.moveTo(x,y); });
  ctx.stroke();
  ctx.strokeStyle = '#30363d'; ctx.setLineDash([4,4]); ctx.beginPath(); ctx.moveTo(0,yZero); ctx.lineTo(w,yZero); ctx.stroke(); ctx.setLineDash([]);
  ctx.fillStyle = '#8b949e'; ctx.font = '10px sans-serif'; ctx.fillText(yLabel, 4, 12);
  ctx.fillStyle = '#58a6ff'; ctx.fillText(maxD.toFixed(2), w-50, 12); ctx.fillStyle = '#f78166'; ctx.fillText(minD.toFixed(2), w-50, h-4);
}

function drawSpectrum(canvas, freqs, mags) {
  const ctx = canvas.getContext('2d');
  const w = canvas.width = canvas.clientWidth;
  const h = canvas.height = 240;
  ctx.clearRect(0,0,w,h);
  const maxM = Math.max(...mags) || 1;
  const barW = Math.max(1, w / freqs.length);
  ctx.fillStyle = 'var(--orange)';
  mags.forEach((m,i)=>{ const bh = (m/maxM)*(h-30); ctx.fillRect(i*barW, h-15-bh, barW-1, bh); });
  ctx.fillStyle = '#8b949e'; ctx.font = '10px sans-serif'; ctx.fillText('Frequency (Hz)', 4, 12);
}

async function loadLevelPage() {
  setActiveNav('navLevel');
  showPage(`
    <div class="card"><h2>Water Level Monitoring</h2>
    <div class="value-row">
      <div class="value-box"><div class="label">Radar Distance</div><div class="val" id="dist">--</div><div class="unit">mm</div></div>
      <div class="value-box"><div class="label">Water Level</div><div class="val" id="lvl">--</div><div class="unit">mm</div></div>
      <div class="value-box"><div class="label">Sensor Height</div><div class="val" id="sh">--</div><div class="unit">mm</div></div>
    </div>
    <canvas id="levelChart"></canvas></div>
    <div class="card"><h2>Level History (Last 200 Samples)</h2><canvas id="histChart"></canvas></div>
  `);
  const levelHist = [], distHist = [];
  async function update() {
    const s = await fetchStatus();
    if(s) {
      document.getElementById('dist').textContent = s.distance_mm?.toFixed(1) ?? '--';
      document.getElementById('lvl').textContent = s.level_mm?.toFixed(1) ?? '--';
      document.getElementById('sh').textContent = s.sensor_height_mm?.toFixed(0) ?? '--';
      if(s.level_mm != null) { levelHist.push(s.level_mm); if(levelHist.length>200) levelHist.shift(); }
      if(s.distance_mm != null) { distHist.push(s.distance_mm); if(distHist.length>200) distHist.shift(); }
      drawChart(document.getElementById('levelChart'), levelHist, '#58a6ff', 'Water Level (mm)');
      drawChart(document.getElementById('histChart'), distHist, '#f78166', 'Radar Distance (mm)');
    }
  }
  setInterval(update, 1000); update();
}

async function loadVelocityPage() {
  setActiveNav('navVel');
  showPage(`
    <div class="card"><h2>Surface Velocity (CDM324 Doppler)</h2>
    <div class="value-row">
      <div class="value-box"><div class="label">Peak Frequency</div><div class="val" id="pf">--</div><div class="unit">Hz</div></div>
      <div class="value-box"><div class="label">Surface Velocity</div><div class="val" id="vel">--</div><div class="unit">m/s</div></div>
      <div class="value-box"><div class="label">Peak Magnitude</div><div class="val" id="pm">--</div><div class="unit">dB</div></div>
    </div>
    <canvas id="specChart"></canvas></div>
    <div class="card"><h2>FFT Spectrum (0 - 8192 Hz)</h2><canvas id="fftChart"></canvas></div>
  `);
  async function update() {
    const s = await fetchStatus();
    if(s) {
      document.getElementById('pf').textContent = s.peak_freq_hz?.toFixed(1) ?? '--';
      document.getElementById('vel').textContent = s.velocity_ms?.toFixed(3) ?? '--';
      document.getElementById('pm').textContent = s.peak_mag_db?.toFixed(1) ?? '--';
      if(s.spectrum_freq && s.spectrum_mag) drawSpectrum(document.getElementById('fftChart'), s.spectrum_freq, s.spectrum_mag);
    }
  }
  setInterval(update, 1000); update();
}

async function loadDaqPage() {
  setActiveNav('navDaq');
  showPage(`
    <div class="card"><h2>Data Acquisition Trends</h2>
    <div class="value-row">
      <div class="value-box"><div class="label">Discharge</div><div class="val" id="q">--</div><div class="unit">m&sup3;/s</div></div>
      <div class="value-box"><div class="label">Alpha (α)</div><div class="val" id="alpha">--</div></div>
      <div class="value-box"><div class="label">Beta (β)</div><div class="val" id="beta">--</div></div>
      <div class="value-box"><div class="label">XS Loaded</div><div class="val" id="xs">--</div></div>
    </div>
    <canvas id="qChart"></canvas></div>
    <div class="card"><h2>Log Download</h2>
    <button class="btn" onclick="window.open('/api/download')">Download CSV Log</button>
    <div id="logList" style="margin-top:12px"></div></div>
  `);
  const qHist = [];
  async function update() {
    const s = await fetchStatus();
    if(s) {
      document.getElementById('q').textContent = s.discharge_m3s?.toFixed(4) ?? '--';
      document.getElementById('alpha').textContent = s.alpha?.toFixed(2) ?? '--';
      document.getElementById('beta').textContent = s.beta?.toFixed(2) ?? '--';
      document.getElementById('xs').textContent = s.xs_loaded ? 'Yes' : 'No';
      if(s.discharge_m3s != null) { qHist.push(s.discharge_m3s); if(qHist.length>200) qHist.shift(); }
      drawChart(document.getElementById('qChart'), qHist, '#f78166', 'Discharge (m³/s)');
    }
    // Load recent log entries
    try {
      const r = await fetch('/api/log?lines=20');
      const text = await r.text();
      document.getElementById('logList').innerHTML = text.split('\n').filter(l=>l).map(l=>`<div class="log-entry">${l}</div>`).join('');
    } catch {}
  }
  setInterval(update, 2000); update();
}

async function loadCalibPage() {
  setActiveNav('navCalib');
  showPage(`
    <div class="card"><h2>Zero-Reference Calibration</h2>
    <p style="color:var(--muted);margin-bottom:12px">Place sensor at known height above riverbed. Enter height in mm.</p>
    <div style="display:flex;gap:12px;flex-wrap:wrap;align-items:center;margin-bottom:16px">
      <input type="number" id="heightInput" placeholder="Sensor height (mm)" min="0" max="10000" value="0">
      <button class="btn" onclick="saveCalib()">Save Calibration</button>
    </div>
    <div class="value-row">
      <div class="value-box"><div class="label">Current Height</div><div class="val" id="curH">--</div><div class="unit">mm</div></div>
      <div class="value-box"><div class="label">Current Level</div><div class="val" id="curL">--</div><div class="unit">mm</div></div>
    </div>
    <div id="calibMsg" style="margin-top:12px;color:var(--orange)"></div>
  `);
  async function update() {
    const s = await fetchStatus();
    if(s) {
      document.getElementById('curH').textContent = s.sensor_height_mm?.toFixed(0) ?? '--';
      document.getElementById('curL').textContent = s.level_mm?.toFixed(1) ?? '--';
      document.getElementById('heightInput').value = s.sensor_height_mm ?? 0;
    }
  }
  window.saveCalib = async () => {
    const h = parseFloat(document.getElementById('heightInput').value);
    if(isNaN(h) || h < 0) return;
    try {
      const r = await fetch(API + '/calib', {
        method: 'POST', headers: {'Content-Type':'application/json'},
        body: JSON.stringify({sensor_height_mm: h})
      });
      if(r.ok) { document.getElementById('calibMsg').textContent = 'Calibration saved!'; setTimeout(()=>document.getElementById('calibMsg').textContent='',2000); }
      else document.getElementById('calibMsg').textContent = 'Failed to save';
    } catch { document.getElementById('calibMsg').textContent = 'Network error'; }
  };
  setInterval(update, 1000); update();
}

// Router
const routes = {'/':loadLevelPage,'/velocity':loadVelocityPage,'/daq':loadDaqPage,'/calib':loadCalibPage};
function route() { const path = location.pathname; (routes[path]||loadLevelPage)(); }
window.addEventListener('popstate', route);
document.addEventListener('click', e=>{ const a=e.target.closest('nav a'); if(a){e.preventDefault();history.pushState(null,'',a.href);route();} });
route();
</script>
</body>
</html>
)HTML";

// ============================================================
// CROSS-SECTION & DISCHARGE COMPUTATION
// ============================================================

float computeWettedArea(float waterLevelMm) {
  float area = 0.0f;
  for(int i = 0; i < XS_COUNT - 1; i++) {
    float y1 = crossSection[i].elev_mm;
    float y2 = crossSection[i+1].elev_mm;
    float x1 = crossSection[i].offset_mm;
    float x2 = crossSection[i+1].offset_mm;

    if(waterLevelMm <= y1 && waterLevelMm <= y2) continue;
    if(waterLevelMm >= y1 && waterLevelMm >= y2) {
      area += (waterLevelMm - (y1 + y2) / 2.0f) * (x2 - x1);
    } else {
      float ratio = (waterLevelMm - y1) / (y2 - y1);
      float xCross = x1 + ratio * (x2 - x1);
      if(waterLevelMm > y1) area += (waterLevelMm - (y1 + waterLevelMm) / 2.0f) * (xCross - x1);
      else area += (waterLevelMm - (waterLevelMm + y2) / 2.0f) * (x2 - xCross);
    }
  }
  return area / 1e6f; // mm² to m²
}

float computeDischarge() {
  if(currentLevel <= 0) return 0.0f;
  float area = computeWettedArea(currentLevel);
  float meanVel = ALPHA_COEFF * currentVelocity;
  return BETA_COEFF * meanVel * area;
}

// ============================================================
// HLK-LD2413 FRAME PARSER
// ============================================================

void onRadarData(float distanceMm) {
  frameCount++;
  currentDistance = distanceMm;
  currentLevel = (sensorHeightMm > 0) ? (sensorHeightMm - distanceMm) : 0.0f;
  // Broadcast via SSE handled in web server
}

void onRadarAck() {
  // Handle command ACKs if needed
}

void feedRadarByte(uint8_t b) {
  switch(radarState) {
    case S_HUNT:
      radarHdr[0]=radarHdr[1]; radarHdr[1]=radarHdr[2]; radarHdr[2]=radarHdr[3]; radarHdr[3]=b;
      if(match4(radarHdr, HDR_DATA)) { radarKind=1; radarState=S_LEN; radarLenIdx=0; }
      else if(match4(radarHdr, HDR_CMD)) { radarKind=2; radarState=S_LEN; radarLenIdx=0; }
      break;
    case S_LEN:
      radarLenBytes[radarLenIdx++] = b;
      if(radarLenIdx == 2) {
        radarPayloadLen = radarLenBytes[0] | (radarLenBytes[1] << 8);
        if(radarKind == 1 && radarPayloadLen == 0x0400) radarPayloadLen = 4;
        if(radarPayloadLen == 0 || radarPayloadLen > sizeof(radarPayload)) { badFrameCount++; radarState=S_HUNT; }
        else { radarPayloadGot=0; radarState=S_PAY; }
      }
      break;
    case S_PAY:
      radarPayload[radarPayloadGot++] = b;
      if(radarPayloadGot == radarPayloadLen) { radarState=S_END; radarEndIdx=0; }
      break;
    case S_END:
      radarEndBytes[radarEndIdx++] = b;
      if(radarEndIdx == 4) {
        if(match4(radarEndBytes, radarKind==1?END_DATA:END_CMD)) {
          if(radarKind == 1 && radarPayloadLen == 4) {
            float f; memcpy(&f, radarPayload, 4); onRadarData(f);
          } else {
            onRadarAck();
          }
        } else badFrameCount++;
        radarState = S_HUNT;
        radarHdr[0]=radarHdr[1]=radarHdr[2]=radarHdr[3]=0;
      }
      break;
  }
}

void radarUartTask(void* pv) {
  for(;;) {
    while(Serial1.available()) feedRadarByte(Serial1.read());
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// ============================================================
// ADC CONTINUOUS HANDLE & CALLBACK (CDM324 Doppler Radar)
// ============================================================
adc_continuous_handle_t cdm324_adc_handle = nullptr;
adc_continuous_evt_cbs_t adc_cbs = {
  .on_conv_done = [](adc_continuous_handle_t handle, const adc_continuous_evt_data_t *edata, void *user_data) -> bool {
    // Data ready - signal FFT task
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(fftDataReady, &xHigherPriorityTaskWoken);
    return xHigherPriorityTaskWoken == pdTRUE;
  }
};

// ============================================================
// FFT TASK (Core 1) - Uses ADC Continuous Mode
// ============================================================

void fftTask(void* pv) {
  int16_t samples[FFT_SIZE];
  float window[FFT_SIZE];
  for(int i=0;i<FFT_SIZE;i++) window[i] = 0.5f * (1 - cos(2*PI*i/(FFT_SIZE-1))); // Hann window

  // 3 channels × FFT_SIZE samples × 2 bytes = 3 * 128 * 2 = 768 bytes
  uint8_t raw_bytes[FFT_SIZE * 3 * sizeof(int16_t)];
  uint32_t bytes_read = 0;

  for(;;) {
    // Wait for ADC conversion done semaphore
    if(xSemaphoreTake(fftDataReady, pdMS_TO_TICKS(100)) == pdTRUE) {
      // Read raw ADC data (interleaved: CH3, CH2, CH4, CH3, CH2, CH4...)
      esp_err_t ret = adc_continuous_read(cdm324_adc_handle, raw_bytes, sizeof(raw_bytes), &bytes_read, 0);
      if(ret == ESP_OK && bytes_read >= FFT_SIZE * 3 * sizeof(int16_t)) {
        // Extract CDM324 channel (pattern 0 = CH3=GPIO4) from interleaved data
        for(int i=0;i<FFT_SIZE;i++) {
          // Each frame has 3 samples (one per channel), each 2 bytes
          int offset = i * 3 * sizeof(int16_t);  // offset to start of frame i
          int16_t raw = *reinterpret_cast<int16_t*>(&raw_bytes[offset]);  // First channel = CDM324
          samples[i] = raw - 2048;
          fftInput[i] = samples[i] * window[i] / 2048.0f;
        }

        // Compute FFT
        FFT.windowing(FFT_WIN_TYP_HANN, FFT_FORWARD);
        FFT.compute(FFT_FORWARD);
        FFT.complexToMagnitude();

        // Find peak (ignore DC and low freq noise)
        float maxMag = 0;
        int maxBin = 0;

        // Spectrum Validity Tracking (Obj 3b)
        fftTotalFrames++;
        bool spectrumValid = false;
        float freqRes = (float)ADC_SAMPLE_RATE / FFT_SIZE; // ~64 Hz/bin
        int startBin = 2; // Skip DC and first bin
        int endBin = FFT_SIZE / 2;

        for(int i=startBin;i<endBin;i++) {
          if(fftOutput[i] > maxMag) { maxMag = fftOutput[i]; maxBin = i; }
        }

        peakFrequency = maxBin * freqRes;
        peakMagnitude = 20.0f * log10f(maxMag + 1e-10f);

        // Check spectrum validity
        spectrumValid = (peakMagnitude > MIN_PEAK_MAG_DB) &&
                        (peakFrequency > MIN_PEAK_FREQ_HZ) &&
                        (peakFrequency < MAX_PEAK_FREQ_HZ);
        if(spectrumValid) fftValidFrames++;

        // Physics-based velocity: vs = c * fc / (2 * f0 * sinθ)
        currentVelocity = peakFrequency * VEL_SCALE;
      }
    }
  }
}

// ============================================================
// BLE CALLBACKS
// ============================================================

class BleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    bleConnected = true;
    if(!apActive) { apStarting = true; }
  }
  void onDisconnect(BLEServer* pServer) {
    bleConnected = false;
    BLEDevice::startAdvertising();
  }
};

class BleCharCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) {
    // Optional: handle characteristic writes
  }
};

// ============================================================
// WEB SERVER HANDLERS
// ============================================================

class CaptiveRequestHandler : public AsyncWebHandler {
public:
  bool canHandle(AsyncWebServerRequest* req) override { return true; }
  void handleRequest(AsyncWebServerRequest* req) override {
    if(!apActive) { req->send(503); return; }
    if(req->host() != WiFi.softAPIP().toString() && req->host() != String(MDNS_NAME) + ".local") {
      req->redirect("http://" + WiFi.softAPIP().toString());
      return;
    }
    req->send_P(200, "text/html", INDEX_HTML);
  }
};

void onStatus(AsyncWebServerRequest* req) {
  static char json[768];
  float spectrumValidityPct = (fftTotalFrames > 0) ? (100.0f * fftValidFrames / fftTotalFrames) : 0.0f;
  snprintf(json, sizeof(json),
    "{\"distance_mm\":%.2f,\"level_mm\":%.1f,\"sensor_height_mm\":%.0f,"
    "\"velocity_ms\":%.3f,\"peak_freq_hz\":%.1f,\"peak_mag_db\":%.1f,"
    "\"discharge_m3s\":%.4f,\"alpha\":%.2f,\"beta\":%.2f,"
    "\"battery_v\":%.2f,\"solar_v\":%.2f,\"spectrum_validity_pct\":%.1f,"
    "\"xs_loaded\":%s,\"timestamp\":%lu}",
    currentDistance, currentLevel, sensorHeightMm,
    currentVelocity, peakFrequency, peakMagnitude,
    currentDischarge, ALPHA_COEFF, BETA_COEFF,
    batteryVoltage, solarVoltage, spectrumValidityPct,
    XS_COUNT > 0 ? "true" : "false", millis()
  );
  req->send(200, "application/json", json);
}

void onCalib(AsyncWebServerRequest* req) {
  if(req->method() == HTTP_GET) {
    static char json[64];
    snprintf(json, sizeof(json), "{\"sensor_height_mm\":%.0f}", sensorHeightMm);
    req->send(200, "application/json", json);
  } else if(req->method() == HTTP_POST) {
    if(req->hasParam("sensor_height_mm", true)) {
      sensorHeightMm = req->getParam("sensor_height_mm", true)->value().toFloat();
      prefs.putFloat("sensorH", sensorHeightMm);
      req->send(200, "application/json", "{\"status\":\"ok\"}");
    } else {
      req->send(400, "application/json", "{\"error\":\"missing sensor_height_mm\"}");
    }
  }
}

void onDownload(AsyncWebServerRequest* req) {
  if(sdReady && SD.exists(LOG_FILE)) {
    req->send(SD, LOG_FILE, "text/csv", true);
  } else {
    req->send(404, "text/plain", "Log file not found");
  }
}

void onLog(AsyncWebServerRequest* req) {
  if(!sdReady || !SD.exists(LOG_FILE)) { req->send(404); return; }
  int lines = 50;
  if(req->hasParam("lines")) lines = req->getParam("lines")->value().toInt();

  File f = SD.open(LOG_FILE, FILE_READ);
  if(!f) { req->send(500); return; }

  // Read last N lines - use static buffer
  static char result[4096];
  char line[128];
  int count = 0;
  result[0] = '\0';
  int total_len = 0;

  while(f.available() && count < lines && total_len < (int)sizeof(result) - 128) {
    int len = f.readBytesUntil('\n', (uint8_t*)line, sizeof(line) - 1);
    line[len] = '\0';
    int add_len = snprintf(result + total_len, sizeof(result) - total_len, "%s\n", line);
    if(add_len > 0) total_len += add_len;
    count++;
  }
  f.close();
  req->send(200, "text/plain", result);
}

void onSpectrum(AsyncWebServerRequest* req) {
  // Return spectrum data for velocity page - use static buffer to avoid heap fragmentation
  static char json[4096];
  char *p = json;
  int len = 0;

  len = snprintf(p, sizeof(json), "{\"freq\":[");
  p += len;

  for(int i=0;i<FFT_SIZE/2;i++) {
    if(i) {
      *p++ = ',';
      len++;
    }
    len = snprintf(p, json + sizeof(json) - p, "%.1f", i * (float)ADC_SAMPLE_RATE / FFT_SIZE);
    p += len;
  }

  len = snprintf(p, json + sizeof(json) - p, "],\"mag\":[");
  p += len;

  for(int i=0;i<FFT_SIZE/2;i++) {
    if(i) {
      *p++ = ',';
      len++;
    }
    len = snprintf(p, json + sizeof(json) - p, "%.4f", fftOutput[i]);
    p += len;
  }

  snprintf(p, json + sizeof(json) - p, "]}");
  req->send(200, "application/json", json);
}

// ============================================================
// SD CARD LOGGING
// ============================================================

void initSD() {
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if(!SD.begin(SD_CS)) {
    Serial.println("SD Card init failed");
    sdReady = false;
    return;
  }
  sdReady = true;
  Serial.println("SD Card initialized");

  // Create CSV header if new file (added battery_v, solar_v, spectrum_validity_pct)
  if(!SD.exists(LOG_FILE)) {
    File f = SD.open(LOG_FILE, FILE_WRITE);
    if(f) {
      f.println("timestamp_ms,level_mm,velocity_ms,discharge_m3s,battery_v,solar_v,spectrum_validity_pct");
      f.close();
    }
  }
}

void logToSD() {
  if(!sdReady) return;
  if(millis() - lastLogTime < currentLogInterval) return; // Dynamic interval
  lastLogTime = millis();

  File f = SD.open(LOG_FILE, FILE_APPEND);
  if(f) {
    float spectrumValidityPct = (fftTotalFrames > 0) ? (100.0f * fftValidFrames / fftTotalFrames) : 0.0f;
    f.printf("%lu,%.1f,%.3f,%.4f,%.2f,%.2f,%.1f\n",
             millis(), currentLevel, currentVelocity, currentDischarge,
             batteryVoltage, solarVoltage, spectrumValidityPct);
    f.close();
  }
}

// ============================================================
// WiFi AP MANAGEMENT
// ============================================================

void startAP() {
  if(apActive) return;
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAP(AP_SSID, AP_PASS);

  // mDNS
  if(MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", HTTP_PORT);
    Serial.printf("mDNS: http://%s.local\n", MDNS_NAME);
  }

  // DNS Server for captive portal
  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());

  // Web Server Routes
  server.on("/api/status", HTTP_GET, onStatus);
  server.on("/api/calib", HTTP_GET, onCalib);
  server.on("/api/calib", HTTP_POST, onCalib);
  server.on("/api/download", HTTP_GET, onDownload);
  server.on("/api/log", HTTP_GET, onLog);
  server.on("/api/spectrum", HTTP_GET, onSpectrum);
  server.addHandler(new CaptiveRequestHandler()).setFilter(ON_AP_FILTER);

  server.begin();
  apActive = true;
  lastClientActivity = millis();
  Serial.printf("AP Started: %s (%s)\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

void stopAP() {
  if(!apActive) return;
  server.end();
  dnsServer.stop();
  MDNS.end();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  apActive = false;
  Serial.println("AP Stopped (power save)");
}

// ============================================================
// SETUP & LOOP
// ============================================================

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== RaGaSa River Radar DAQ ===");

  // Preferences
  prefs.begin("radar", false);
  sensorHeightMm = prefs.getFloat("sensorH", 0.0f);
  Serial.printf("Loaded sensor height: %.0f mm\n", sensorHeightMm);

  // HLK-LD2413 UART
  Serial1.setRxBufferSize(512);
  Serial1.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX, RADAR_TX);
  xTaskCreatePinnedToCore(radarUartTask, "RadarUART", 4096, nullptr, 2, nullptr, 1);

  // ADC Continuous Mode for CDM324 + Battery + Solar (3 channels)
  adc_continuous_handle_cfg_t adc_handle_cfg = {
    .max_store_buf_size = ADC_DMA_BUF_COUNT * ADC_DMA_BUF_LEN * sizeof(int16_t) * 3,
    .conv_frame_size = ADC_DMA_BUF_LEN * sizeof(int16_t),
    .flags = { .flush_pool = 1 }
  };
  ESP_ERROR_CHECK(adc_continuous_new_handle(&adc_handle_cfg, &cdm324_adc_handle));

  // 3 patterns: CDM324 (CH3), Battery (CH2=GPIO3), Solar (CH4=GPIO5)
  adc_digi_pattern_config_t adc_patterns[3] = {
    { .atten = ADC_ATTEN, .channel = CDM324_ADC_CH, .unit = ADC_UNIT, .bit_width = ADC_BITWIDTH_12 },  // GPIO4 = ADC1_CH3
    { .atten = ADC_ATTEN, .channel = BATT_ADC_CH,   .unit = ADC_UNIT, .bit_width = ADC_BITWIDTH_12 },  // GPIO3 = ADC1_CH2
    { .atten = ADC_ATTEN, .channel = SOLAR_ADC_CH,  .unit = ADC_UNIT, .bit_width = ADC_BITWIDTH_12 }   // GPIO5 = ADC1_CH4
  };

  adc_continuous_config_t adc_config = {
    .pattern_num = 3,
    .adc_pattern = adc_patterns,
    .sample_freq_hz = ADC_SAMPLE_RATE,
    .conv_mode = ADC_CONV_SINGLE_UNIT_1,
    .format = ADC_DIGI_OUTPUT_FORMAT_TYPE1
  };
  ESP_ERROR_CHECK(adc_continuous_config(cdm324_adc_handle, &adc_config));
  ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(cdm324_adc_handle, &adc_cbs, nullptr));
  ESP_ERROR_CHECK(adc_continuous_start(cdm324_adc_handle));

  // ADC Calibration (ESP-IDF 5.x API) - store globally for battery/solar reading
  adc_cali_curve_fitting_config_t cali_config = {
    .unit_id = ADC_UNIT_1,
    .atten = ADC_ATTEN,
    .bitwidth = ADC_BITWIDTH_12,
  };
  if (adc_cali_create_scheme_curve_fitting(&cali_config, &adc_cali_handle) == ESP_OK) {
    Serial.println("ADC calibration enabled");
  } else {
    Serial.println("ADC calibration failed, using raw values");
  }

  fftDataReady = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(fftTask, "FFT", 8192, nullptr, 3, &fftTaskHandle, 1);

  // SD Card
  initSD();

  // BLE
  BLEDevice::init(BLE_DEVICE_NAME);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new BleServerCallbacks());

  BLEService* service = bleServer->createService(BLE_SERVICE_UUID);
  bleChar = service->createCharacteristic(
    BLE_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY
  );
  bleChar->setCallbacks(new BleCharCallbacks());
  bleChar->addDescriptor(new BLE2902());
  bleChar->setValue("RaGaSa Ready");
  service->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BLE_SERVICE_UUID);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  adv->setMaxPreferred(0x12);
  BLEDevice::startAdvertising();
  Serial.println("BLE Advertising started");

  // Initial AP start
  startAP();
}

// Read battery/solar voltage from ADC (call from loop, not ISR)
// GPIO3 = ADC1_CH2, GPIO5 = ADC1_CH4
void readBatterySolar() {
  if(adc_cali_handle == nullptr) return;

  // Read raw ADC values using GPIO numbers for one-shot read
  int batt_raw = analogRead(3);   // GPIO3 = ADC1_CH2
  int solar_raw = analogRead(5);  // GPIO5 = ADC1_CH4

  int batt_mv = 0, solar_mv = 0;
  adc_cali_raw_to_voltage(adc_cali_handle, batt_raw, &batt_mv);
  adc_cali_raw_to_voltage(adc_cali_handle, solar_raw, &solar_mv);

  batteryVoltage = (batt_mv / 1000.0f) * BATT_DIVIDER_RATIO;
  solarVoltage = (solar_mv / 1000.0f) * SOLAR_DIVIDER_RATIO;
}

// Update hybrid logging interval based on rate of change
void updateLogInterval() {
  uint32_t now = millis();
  if(now - lastRateCheckMs < 1000) return;  // check once per second
  lastRateCheckMs = now;

  float levelRate = fabs(currentLevel - lastLevel);  // mm/s
  float velRate = fabs(currentVelocity - lastVel);   // m/s
  lastLevel = currentLevel;
  lastVel = currentVelocity;

  bool event = (levelRate > LEVEL_CHANGE_THRESHOLD_MM) || (velRate > VEL_CHANGE_THRESHOLD_MS);
  currentLogInterval = event ? LOG_INTERVAL_FAST_MS : LOG_INTERVAL_BASE_MS;
}

void loop() {
  // Handle BLE wake -> AP start
  if(apStarting && !apActive) {
    startAP();
    apStarting = false;
  }

  // AP Inactivity Timeout
  if(apActive && millis() - lastClientActivity > AP_TIMEOUT_MS) {
    stopAP();
  }

  // DNS Server (captive portal)
  if(apActive) dnsServer.processNextRequest();

  // Read battery/solar (every loop iteration ~fast)
  readBatterySolar();

  // Update logging interval (hybrid)
  updateLogInterval();

  // Compute discharge
  currentDischarge = computeDischarge();

  // Log to SD (with dynamic interval)
  logToSD();

  // Memory monitor (every 30 seconds)
  static uint32_t lastMemPrint = 0;
  if(millis() - lastMemPrint > 30000) {
    Serial.printf("Free heap: %d bytes (min: %d)\n", ESP.getFreeHeap(), ESP.getMinFreeHeap());
    Serial.printf("Batt: %.2fV  Solar: %.2fV  Spectrum valid: %.1f%%  Log interval: %lums\n",
                  batteryVoltage, solarVoltage,
                  (fftTotalFrames > 0) ? (100.0f * fftValidFrames / fftTotalFrames) : 0.0f,
                  currentLogInterval);
    lastMemPrint = millis();
  }

  // Update activity on web requests (handled by async server callbacks)

  vTaskDelay(pdMS_TO_TICKS(100));
}