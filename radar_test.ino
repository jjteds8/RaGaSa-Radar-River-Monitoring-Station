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
#include <arduinoFFT.h>

// ============================================================
// CONFIGURATION & PIN DEFINITIONS
// ============================================================

// HLK-LD2413 UART
#define RADAR_RX        6
#define RADAR_TX        7
#define RADAR_BAUD      115200

// CDM324 Doppler ADC (I2S)
#define CDM324_ADC_CH   ADC1_CHANNEL_3  // GPIO4
#define I2S_SAMPLE_RATE 16384           // 16.384 kHz
#define FFT_SIZE        256
#define I2S_DMA_BUF_COUNT 4
#define I2S_DMA_BUF_LEN   FFT_SIZE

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
ArduinoFFT<float> FFT = ArduinoFFT<float>(fftInput, fftOutput, FFT_SIZE, I2S_SAMPLE_RATE);
TaskHandle_t fftTaskHandle = nullptr;
SemaphoreHandle_t fftDataReady = nullptr;
float peakFrequency = 0.0f;
float peakMagnitude = 0.0f;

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
// FFT TASK (Core 1)
// ============================================================

void fftTask(void* pv) {
  int16_t samples[FFT_SIZE];
  size_t bytesRead;
  float window[FFT_SIZE];
  for(int i=0;i<FFT_SIZE;i++) window[i] = 0.5f * (1 - cos(2*PI*i/(FFT_SIZE-1))); // Hann window

  for(;;) {
    // Read I2S DMA buffer
    esp_err_t ret = i2s_read(I2S_NUM_0, (void*)samples, sizeof(samples), &bytesRead, portMAX_DELAY);
    if(ret == ESP_OK && bytesRead == sizeof(samples)) {
      // Apply window and convert to float
      for(int i=0;i<FFT_SIZE;i++) {
        fftInput[i] = samples[i] * window[i] / 32768.0f; // Normalize to [-1,1]
      }

      // Compute FFT
      FFT.windowing(FFT_WIN_TYP_HANN, FFT_FORWARD);
      FFT.compute(FFT_FORWARD);
      FFT.complexToMagnitude();

      // Find peak (ignore DC and low freq noise)
      float maxMag = 0;
      int maxBin = 0;
      float freqRes = (float)I2S_SAMPLE_RATE / FFT_SIZE; // ~64 Hz/bin
      int startBin = 2; // Skip DC and first bin
      int endBin = FFT_SIZE / 2;

      for(int i=startBin;i<endBin;i++) {
        if(fftOutput[i] > maxMag) { maxMag = fftOutput[i]; maxBin = i; }
      }

      peakFrequency = maxBin * freqRes;
      peakMagnitude = 20.0f * log10f(maxMag + 1e-10f);

      // Physics-based velocity: vs = c * fc / (2 * f0 * sinθ)
      currentVelocity = peakFrequency * VEL_SCALE;

      // Signal data ready
      xSemaphoreGive(fftDataReady);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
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
  String json = "{";
  json += "\"distance_mm\":" + String(currentDistance, 2) + ",";
  json += "\"level_mm\":" + String(currentLevel, 1) + ",";
  json += "\"sensor_height_mm\":" + String(sensorHeightMm, 0) + ",";
  json += "\"velocity_ms\":" + String(currentVelocity, 3) + ",";
  json += "\"peak_freq_hz\":" + String(peakFrequency, 1) + ",";
  json += "\"peak_mag_db\":" + String(peakMagnitude, 1) + ",";
  json += "\"discharge_m3s\":" + String(currentDischarge, 4) + ",";
  json += "\"alpha\":" + String(ALPHA_COEFF, 2) + ",";
  json += "\"beta\":" + String(BETA_COEFF, 2) + ",";
  json += "\"xs_loaded\":" + String(XS_COUNT > 0 ? "true" : "false") + ",";
  json += "\"timestamp\":" + String(millis());
  json += "}";
  req->send(200, "application/json", json);
}

void onCalib(AsyncWebServerRequest* req) {
  if(req->method() == HTTP_GET) {
    String json = "{\"sensor_height_mm\":" + String(sensorHeightMm, 0) + "}";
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

  // Read last N lines
  String result = "";
  String line;
  int count = 0;
  while(f.available() && count < lines) {
    line = f.readStringUntil('\n');
    result = line + "\n" + result;
    count++;
  }
  f.close();
  req->send(200, "text/plain", result);
}

void onSpectrum(AsyncWebServerRequest* req) {
  // Return spectrum data for velocity page
  String json = "{\"freq\":[";
  for(int i=0;i<FFT_SIZE/2;i++) {
    if(i) json += ",";
    json += String(i * (float)I2S_SAMPLE_RATE / FFT_SIZE, 1);
  }
  json += "],\"mag\":[";
  for(int i=0;i<FFT_SIZE/2;i++) {
    if(i) json += ",";
    json += String(fftOutput[i], 4);
  }
  json += "]}";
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

  // Create CSV header if new file
  if(!SD.exists(LOG_FILE)) {
    File f = SD.open(LOG_FILE, FILE_WRITE);
    if(f) {
      f.println("timestamp_ms,level_mm,velocity_ms,discharge_m3s");
      f.close();
    }
  }
}

void logToSD() {
  if(!sdReady) return;
  if(millis() - lastLogTime < 1000) return; // Log at 1 Hz
  lastLogTime = millis();

  File f = SD.open(LOG_FILE, FILE_APPEND);
  if(f) {
    f.printf("%lu,%.1f,%.3f,%.4f\n", millis(), currentLevel, currentVelocity, currentDischarge);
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

  // I2S ADC for CDM324
  i2s_config_t i2sConfig = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN),
    .sample_rate = I2S_SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S_MSB,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = I2S_DMA_BUF_COUNT,
    .dma_buf_len = I2S_DMA_BUF_LEN,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };
  i2s_driver_install(I2S_NUM_0, &i2sConfig, 0, nullptr);
  i2s_set_adc_mode(ADC_UNIT_1, CDM324_ADC_CH);
  i2s_adc_enable(I2S_NUM_0);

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

  // Compute discharge
  currentDischarge = computeDischarge();

  // Log to SD
  logToSD();

  // Update activity on web requests (handled by async server callbacks)

  vTaskDelay(pdMS_TO_TICKS(100));
}