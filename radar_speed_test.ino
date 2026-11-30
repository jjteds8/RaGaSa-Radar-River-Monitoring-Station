/*
  Radar speed test - ESP32 (Arduino core 3.x), NO external libraries

  Same hardware setup as radar_daq: IF input on ADC_PIN (GPIO4), 8 kHz sampling,
  own Wi-Fi AP "RadarDAQ", mDNS http://radar.local (fallback http://192.168.4.1).

  The ESP32 runs the FFT itself and the page shows:
    - speed in km/h and m/s (big number)
    - signal diagnostics: DC bias, Vpp, clipping, SNR
    - a small spectrum plot and a max-hold speed
  The same numbers are printed on Serial (115200).

  Speed = f * c / (2 * f0) = f * 0.006212 m/s per Hz (CDM324, 24.125 GHz).
  Single channel, so no direction: it shows speed only.

  Board: ESP32S3 Dev Module, USB CDC On Boot: Enabled.
*/

#include <Arduino.h>
#include "soc/soc_caps.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <math.h>

// ---------------- configuration ----------------
#define ADC_PIN 4
#define FS_HZ 8000
static const char *AP_SSID = "RadarDAQ";
static const char *AP_PASS = "radar1234";
static const char *HOSTNAME = "radar";

// detection tuning
#define F_MIN_HZ 30.0f        // ignore below this (about 0.7 km/h): mains hum, drift
#define F_MAX_HZ 2800.0f      // matches the amplifier low-pass
#define SNR_MIN 6.0f          // peak must be this many times the average noise bin
#define AMP_MIN 4.0f          // and at least this many ADC counts of amplitude

#define BEAM_ANGLE_DEG 45.0f   // RAGASA paper Eq. 4: v = f*c / (2*f0*sin(theta)), theta = 45 deg (about 113.7 Hz per m/s)
#define MS_PER_HZ (299792458.0f / (2.0f * 24.125e9f * sinf(BEAM_ANGLE_DEG * 3.14159265f / 180.0f)))
#define KMH_PER_HZ (3.6f * MS_PER_HZ)

#if CONFIG_IDF_TARGET_ESP32 && (ADC_PIN == 0 || ADC_PIN == 2 || ADC_PIN == 4 || ADC_PIN == 12 || ADC_PIN == 13 || ADC_PIN == 14 || ADC_PIN == 15 || ADC_PIN == 25 || ADC_PIN == 26 || ADC_PIN == 27)
#error "ADC_PIN is on ADC2, which does not work with Wi-Fi on the classic ESP32. Use an ADC1 pin: GPIO32, 33, 34, 35, 36 or 39."
#endif

#define N 2048                     // FFT size: 256 ms window, 3.9 Hz bins
#define RING_SIZE 8192
#define RING_MASK (RING_SIZE - 1)
#define NBARS 128

// ---------------- sampling ----------------
static uint16_t ring[RING_SIZE];
static volatile uint32_t total = 0;
static TaskHandle_t samplerHandle = nullptr;
static hw_timer_t *tmr = nullptr;

void IRAM_ATTR onTimer() {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(samplerHandle, &woken);
  if (woken) portYIELD_FROM_ISR();
}

void samplerTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdFALSE, portMAX_DELAY);
    uint16_t v = analogRead(ADC_PIN);
    uint32_t t = total;
    ring[t & RING_MASK] = v;
    total = t + 1;
  }
}

// ---------------- analysis ----------------
static float re[N], im[N], mag[N / 2], win[N], cs[N / 2], sn[N / 2];

struct Result {
  float hz = 0, kmh = 0, snr = 0, amp = 0, mean = 0;
  int mn = 0, mx = 0;
  bool valid = false, clip = false;
  const char *msg = "starting";
  uint8_t bars[NBARS] = {0};
} R;

static void fft() {
  for (int i = 1, j = 0; i < N; i++) {
    int b = N >> 1;
    for (; j & b; b >>= 1) j ^= b;
    j ^= b;
    if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
  }
  for (int len = 2; len <= N; len <<= 1) {
    int h = len >> 1, step = N / len;
    for (int i = 0; i < N; i += len) {
      for (int k = 0; k < h; k++) {
        float wr = cs[k * step], wi = sn[k * step];
        int p = i + k, q = p + h;
        float vr = re[q] * wr - im[q] * wi, vi = re[q] * wi + im[q] * wr;
        re[q] = re[p] - vr; im[q] = im[p] - vi;
        re[p] += vr;        im[p] += vi;
      }
    }
  }
}

static void analyze() {
  uint32_t t = total;
  if (t < N) return;
  uint32_t s0 = t - N;

  double sum = 0;
  int mn = 4095, mx = 0;
  for (int i = 0; i < N; i++) {
    int v = ring[(s0 + i) & RING_MASK];
    re[i] = v; sum += v;
    if (v < mn) mn = v;
    if (v > mx) mx = v;
  }
  float mean = sum / N;
  for (int i = 0; i < N; i++) { re[i] = (re[i] - mean) * win[i]; im[i] = 0; }
  fft();

  int kmax = (int)(F_MAX_HZ * N / FS_HZ);
  if (kmax > N / 2 - 2) kmax = N / 2 - 2;
  int kmin = (int)ceilf(F_MIN_HZ * N / FS_HZ);

  int pk = kmin; float pkm = -1, tot = 0;
  for (int k = 1; k <= kmax; k++) {
    mag[k] = hypotf(re[k], im[k]);
    if (k >= kmin) {
      tot += mag[k];
      if (mag[k] > pkm) { pkm = mag[k]; pk = k; }
    }
  }
  // noise = average of band bins excluding the peak neighbourhood
  float ex = 0; int exn = 0;
  for (int k = pk - 3; k <= pk + 3; k++) if (k >= kmin && k <= kmax) { ex += mag[k]; exn++; }
  int cnt = kmax - kmin + 1 - exn;
  float noise = (cnt > 0) ? (tot - ex) / cnt : 1;
  if (noise < 1e-3f) noise = 1e-3f;

  float amp = pkm / (N / 2) / 0.5f;     // counts (Hann coherent gain 0.5)
  float snr = pkm / noise;
  float hz = pk * (float)FS_HZ / N;
  if (pk > kmin && pk < kmax) {         // parabolic interpolation
    float a = mag[pk - 1], b = mag[pk], c = mag[pk + 1];
    float den = a - 2 * b + c;
    if (fabsf(den) > 1e-6f) hz = (pk + 0.5f * (a - c) / den) * (float)FS_HZ / N;
  }

  bool clip = (mn <= 20 || mx >= 4075);
  bool valid = (amp >= AMP_MIN && snr >= SNR_MIN && !clip);

  const char *msg;
  if (clip) msg = "Clipping: signal too big, reduce gain or check bias";
  else if (mean < 1400 || mean > 2700) msg = "DC bias is off: check VREF, R_IN, R_MID";
  else if ((mx - mn) < 6) msg = "Flat line: no signal. Check radar power and amplifier";
  else if (!valid) msg = "Noise only: move something in front of the radar";
  else msg = "Target detected";

  R.hz = hz; R.kmh = hz * KMH_PER_HZ; R.snr = snr; R.amp = amp; R.mean = mean;
  R.mn = mn; R.mx = mx; R.valid = valid; R.clip = clip; R.msg = msg;

  int g = kmax / NBARS; if (g < 1) g = 1;
  for (int b = 0; b < NBARS; b++) {
    float m = 0;
    for (int k = b * g + 1; k <= (b + 1) * g && k <= kmax; k++) if (mag[k] > m) m = mag[k];
    float a = m / (N / 2) / 0.5f;
    float db = 20.0f * log10f(a / 2048.0f + 1e-6f);
    int v = (int)((db + 100.0f) * 2.55f);
    R.bars[b] = (uint8_t)constrain(v, 0, 255);
  }
}

// ---------------- web ----------------
static WebServer server(80);

static const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Radar speed</title>
<style>
body{font:15px system-ui,sans-serif;margin:10px;background:#111;color:#eee;text-align:center}
#v{font-size:84px;font-weight:600;line-height:1.1}
#u{font-size:22px;color:#aaa}
#m{margin:8px 0;padding:8px;border-radius:8px;background:#333}
.ok{background:#164}.bad{background:#611}.warn{background:#641}
canvas{width:100%;height:130px;background:#000;border:1px solid #333}
#d{font-family:ui-monospace,monospace;font-size:13px;line-height:1.6;color:#bbb}
button{background:#2a6;color:#fff;border:0;padding:10px 16px;border-radius:6px;font-size:15px}
</style></head><body>
<div id="v">--</div><div id="u">km/h</div>
<div id="s2">&nbsp;</div>
<div id="m">connecting...</div>
<canvas id="c"></canvas>
<div style="font-size:12px;color:#888">0 Hz ........ spectrum ........ 2.8 kHz</div>
<div id="d"></div>
<div>Max hold: <b id="mh">0.0</b> km/h <button id="rs">Reset</button></div>
<script>
const $=id=>document.getElementById(id);let mh=0;
const c=$('c');c.width=c.clientWidth*devicePixelRatio;c.height=c.clientHeight*devicePixelRatio;
$('rs').onclick=()=>{mh=0;$('mh').textContent='0.0'};
async function poll(){
 try{
  const j=await (await fetch('/s',{cache:'no-store'})).json();
  if(j.ok){$('v').textContent=j.kmh.toFixed(1);$('s2').textContent=(j.kmh/3.6).toFixed(2)+' m/s  |  '+j.hz.toFixed(0)+' Hz';
   if(j.kmh>mh){mh=j.kmh;$('mh').textContent=mh.toFixed(1)}}
  else{$('v').textContent='--';$('s2').innerHTML='&nbsp;'}
  const m=$('m');m.textContent=j.msg;m.className=j.ok?'ok':(j.clip||j.msg.indexOf('bias')>=0||j.msg.indexOf('Flat')>=0)?'bad':'warn';
  $('d').innerHTML='mean '+j.mean.toFixed(0)+' counts ('+(j.mean*3.3/4095).toFixed(2)+' V) | min '+j.mn+' max '+j.mx+'<br>Vpp '+((j.mx-j.mn)*3.3/4095).toFixed(3)+' V | peak amp '+j.amp.toFixed(1)+' counts | SNR '+j.snr.toFixed(1)+'x';
  const g=c.getContext('2d'),W=c.width,H=c.height,n=j.sp.length;g.clearRect(0,0,W,H);g.fillStyle=j.ok?'#3c8':'#e93';
  for(let i=0;i<n;i++){const h=j.sp[i]/255*H;g.fillRect(i*W/n,H-h,Math.max(1,W/n-1),h)}
 }catch(e){$('m').textContent='disconnected';$('m').className='bad'}
 setTimeout(poll,150);
}
poll();
</script></body></html>)HTML";

void handleStatus() {
  String j;
  j.reserve(900);
  j += "{\"ok\":";   j += R.valid ? "true" : "false";
  j += ",\"clip\":"; j += R.clip ? "true" : "false";
  j += ",\"hz\":";   j += String(R.hz, 1);
  j += ",\"kmh\":";  j += String(R.kmh, 2);
  j += ",\"snr\":";  j += String(R.snr, 1);
  j += ",\"amp\":";  j += String(R.amp, 1);
  j += ",\"mean\":"; j += String(R.mean, 0);
  j += ",\"mn\":";   j += R.mn;
  j += ",\"mx\":";   j += R.mx;
  j += ",\"msg\":\""; j += R.msg; j += "\",\"sp\":[";
  for (int i = 0; i < NBARS; i++) { if (i) j += ','; j += R.bars[i]; }
  j += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);

  for (int i = 0; i < N; i++) win[i] = 0.5f - 0.5f * cosf(2 * PI * i / (N - 1));
  for (int k = 0; k < N / 2; k++) { cs[k] = cosf(-2 * PI * k / N); sn[k] = sinf(-2 * PI * k / N); }

  analogReadResolution(12);
  analogSetPinAttenuation(ADC_PIN, ADC_11db);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 2);
  WiFi.setSleep(false);
  Serial.printf("AP \"%s\"  IP %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("mDNS: http://%s.local\n", HOSTNAME);
  }

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/s", HTTP_GET, handleStatus);
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();

#if SOC_CPU_CORES_NUM > 1
  xTaskCreatePinnedToCore(samplerTask, "adc", 4096, nullptr, configMAX_PRIORITIES - 2, &samplerHandle, 1);
#else
  xTaskCreate(samplerTask, "adc", 4096, nullptr, configMAX_PRIORITIES - 2, &samplerHandle);
#endif
  tmr = timerBegin(1000000);
  timerAttachInterrupt(tmr, &onTimer);
  timerAlarm(tmr, 1000000 / FS_HZ, true, 0);
}

void loop() {
  static uint32_t last = 0;
  server.handleClient();
  if (millis() - last >= 100) {
    last = millis();
    analyze();
    static uint32_t lastPrint = 0;
    if (millis() - lastPrint >= 500) {
      lastPrint = millis();
      Serial.printf("%s | %.1f km/h  %.0f Hz  snr %.1f  amp %.1f  mean %.0f  min %d max %d\n",
                    R.valid ? "TARGET" : "idle  ", R.kmh, R.hz, R.snr, R.amp, R.mean, R.mn, R.mx);
    }
  }
  delay(1);
}
