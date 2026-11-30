/*
  Radar IF data acquisition - ESP32 (Arduino core 3.x), NO external libraries

  - Samples the amplified CDM324 IF signal on ADC_PIN at FS_HZ (timer driven)
  - Runs its own Wi-Fi access point and the built-in WebServer
  - mDNS:  http://radar.local   (fallback: http://192.168.4.1)
  - Live view: scope + FFT + Doppler speed (the page polls /d for new samples)
  - Record in the browser and download CSV (works on iPad/phone)
  - Or download a CSV straight from the device:  /log.csv?sec=10
    (while a device CSV is downloading, the live page pauses)

  Board: ESP32S3 Dev Module (or ESP32C3 Dev Module), USB CDC On Boot: Enabled.
  Uses only libraries that ship with the esp32 board package.
*/

#include <Arduino.h>
#include "soc/soc_caps.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>

// ---------------- configuration ----------------
#define ADC_PIN 4
#define FS_HZ 8000
static const char *AP_SSID = "RadarDAQ";
static const char *AP_PASS = "radar1234";   // 8+ characters
static const char *HOSTNAME = "radar";      // -> radar.local

// On the classic ESP32, ADC2 pins cannot be read while Wi-Fi is on.
#if CONFIG_IDF_TARGET_ESP32 && (ADC_PIN == 0 || ADC_PIN == 2 || ADC_PIN == 4 || ADC_PIN == 12 || ADC_PIN == 13 || ADC_PIN == 14 || ADC_PIN == 15 || ADC_PIN == 25 || ADC_PIN == 26 || ADC_PIN == 27)
#error "ADC_PIN is on ADC2, which does not work with Wi-Fi on the classic ESP32. Use an ADC1 pin: GPIO32, 33, 34, 35, 36 or 39."
#endif

#define RING_SIZE 16384            // samples, power of 2 (32 kB)
#define RING_MASK (RING_SIZE - 1)
#define MAXN 2000                  // max samples per /d response

// ---------------- sampling ----------------
static uint16_t ring[RING_SIZE];
static volatile uint32_t total = 0;      // samples written so far
static volatile uint32_t isrCount = 0;   // timer ticks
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
    ulTaskNotifyTake(pdFALSE, portMAX_DELAY);   // one tick per sample
    uint16_t v = analogRead(ADC_PIN);
    uint32_t t = total;
    ring[t & RING_MASK] = v;
    total = t + 1;
  }
}

// ---------------- web ----------------
static WebServer server(80);

// Speed shown in the page assumes the paper's 45 degree beam: 113.7 Hz per m/s = 31.61 Hz per km/h (use f/44.68 for a beam along the flow).
static const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Radar DAQ</title>
<style>
body{font:14px system-ui,sans-serif;margin:8px;background:#111;color:#eee}
canvas{width:100%;height:170px;background:#000;display:block;margin:6px 0;border:1px solid #333}
button,a.b{background:#2a6;color:#fff;border:0;padding:10px 14px;border-radius:6px;margin:4px 4px 4px 0;font-size:14px;text-decoration:none;display:inline-block}
button:disabled{background:#444}
#info{font-family:ui-monospace,monospace;line-height:1.5}
</style></head><body>
<b>Radar DAQ</b> <span id="st">connecting...</span>
<canvas id="sc"></canvas><canvas id="sp"></canvas>
<div id="info"></div>
<button id="rec">Record</button><button id="dl" disabled>Download CSV</button>
<a class="b" href="/log.csv?sec=10" download>Device CSV (10 s)</a>
<script>
let FS=8000,exp=0,gaps=0,recOn=false,rec=[];
const N=2048,buf=new Float32Array(N);let w=0;
const $=id=>document.getElementById(id);
const sc=$('sc'),sp=$('sp');
function fit(c){c.width=c.clientWidth*devicePixelRatio;c.height=c.clientHeight*devicePixelRatio}
fit(sc);fit(sp);
async function poll(){
 try{
  const r=await fetch('/d?s='+exp,{cache:'no-store'});
  const ab=await r.arrayBuffer();
  if(ab.byteLength>=8){
   const dv=new DataView(ab),start=dv.getUint32(0,true),n=dv.getUint16(4,true);
   FS=dv.getUint16(6,true);
   const s=new Uint16Array(ab,8,n);
   if(exp!==0&&start>exp)gaps+=start-exp;
   exp=start+n;
   for(let i=0;i<n;i++){buf[w]=s[i];w=(w+1)%N}
   if(recOn&&n)rec.push({start:start,s:s.slice()});
  }
  $('st').textContent='live';
 }catch(e){$('st').textContent='disconnected'}
 setTimeout(poll,30);
}
poll();
function fft(re,im){const n=re.length;
 for(let i=1,j=0;i<n;i++){let b=n>>1;for(;j&b;b>>=1)j^=b;j^=b;if(i<j){let t=re[i];re[i]=re[j];re[j]=t;t=im[i];im[i]=im[j];im[j]=t}}
 for(let len=2;len<=n;len<<=1){const a=-2*Math.PI/len,wr=Math.cos(a),wi=Math.sin(a),h=len>>1;
  for(let i=0;i<n;i+=len){let cr=1,ci=0;
   for(let k=0;k<h;k++){const p=i+k,q=p+h;
    const vr=re[q]*cr-im[q]*ci,vi=re[q]*ci+im[q]*cr;
    re[q]=re[p]-vr;im[q]=im[p]-vi;re[p]+=vr;im[p]+=vi;
    const t=cr*wr-ci*wi;ci=cr*wi+ci*wr;cr=t}}}}
function draw(){
 const x=new Float32Array(N);let mn=1e9,mx=-1e9,sum=0;
 for(let i=0;i<N;i++){const v=buf[(w+i)%N];x[i]=v;sum+=v;if(v<mn)mn=v;if(v>mx)mx=v}
 const mean=sum/N;
 let g=sc.getContext('2d'),W=sc.width,H=sc.height;
 g.clearRect(0,0,W,H);g.strokeStyle='#3c8';g.beginPath();
 for(let i=0;i<N;i++){const px=i/N*W,py=H-(x[i]/4095)*H;i?g.lineTo(px,py):g.moveTo(px,py)}
 g.stroke();g.strokeStyle='#555';g.beginPath();g.moveTo(0,H/2);g.lineTo(W,H/2);g.stroke();
 const re=new Float32Array(N),im=new Float32Array(N);
 for(let i=0;i<N;i++)re[i]=(x[i]-mean)*(0.5-0.5*Math.cos(2*Math.PI*i/(N-1)));
 fft(re,im);
 const fmax=Math.min(3000,FS/2),kmax=Math.floor(fmax/FS*N);
 const db=new Float32Array(kmax);let pk=0,pv=-200;
 for(let k=1;k<kmax;k++){
  const a=Math.hypot(re[k],im[k])/(N/2)/0.5;
  db[k]=20*Math.log10(a/2048+1e-6);
  if(k>3&&db[k]>pv){pv=db[k];pk=k}}
 g=sp.getContext('2d');W=sp.width;H=sp.height;g.clearRect(0,0,W,H);
 g.strokeStyle='#e93';g.beginPath();
 for(let k=1;k<kmax;k++){const px=k/kmax*W,py=H*(1-(Math.max(-100,db[k])+100)/100);k>1?g.lineTo(px,py):g.moveTo(px,py)}
 g.stroke();
 const f=pk*FS/N;
 $('info').innerHTML='mean '+mean.toFixed(0)+' counts ('+(mean*3.3/4095).toFixed(2)+' V) &nbsp; Vpp '+((mx-mn)*3.3/4095).toFixed(3)+' V<br>'
  +'peak '+f.toFixed(1)+' Hz &nbsp; speed '+(f/31.61).toFixed(2)+' km/h ('+pv.toFixed(0)+' dBFS)<br>'
  +'fs '+FS+' Hz &nbsp; dropped '+gaps+(recOn?'<br>recording '+rec.length+' blocks':'');
}
setInterval(draw,100);
$('rec').onclick=()=>{
 if(!recOn){rec=[];recOn=true;$('rec').textContent='Stop';$('dl').disabled=true}
 else{recOn=false;$('rec').textContent='Record';$('dl').disabled=!rec.length}
};
$('dl').onclick=()=>{
 const rows=['n,t_us,raw'],s0=rec[0].start;
 for(const c of rec)for(let i=0;i<c.s.length;i++){const n=c.start-s0+i;rows.push(n+','+Math.round(n*1e6/FS)+','+c.s[i])}
 const a=document.createElement('a');
 a.href=URL.createObjectURL(new Blob([rows.join('\n')],{type:'text/csv'}));
 a.download='radar_'+Date.now()+'.csv';document.body.appendChild(a);a.click();a.remove();
};
</script></body></html>)HTML";

// Binary block: [u32 start][u16 n][u16 fs][n x u16 samples], little endian.
void handleData() {
  uint32_t s = strtoul(server.arg("s").c_str(), nullptr, 10);
  uint32_t t = total;
  uint32_t start = s;
  if (s == 0 || s > t || t - s > RING_SIZE - MAXN) {      // first call, reboot, or fell behind
    start = (t > 1024) ? t - 1024 : 0;
  }
  uint32_t n = t - start;
  if (n > MAXN) n = MAXN;

  static uint16_t out[4 + MAXN];
  memcpy(out, &start, 4);
  out[2] = (uint16_t)n;
  out[3] = (uint16_t)FS_HZ;
  for (uint32_t i = 0; i < n; i++) out[4 + i] = ring[(start + i) & RING_MASK];

  size_t bytes = (4 + n) * 2;
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(bytes);
  server.send(200, "application/octet-stream", "");
  server.sendContent((const char *)out, bytes);
}

// Streams a CSV in real time for ?sec=N seconds (1..600). Blocks the server meanwhile.
void handleCsv() {
  int sec = server.hasArg("sec") ? server.arg("sec").toInt() : 10;
  sec = constrain(sec, 1, 600);
  uint32_t n0 = total, next = n0, end = n0 + (uint32_t)sec * FS_HZ;

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Content-Disposition", "attachment; filename=\"radar.csv\"");
  server.send(200, "text/csv", "");
  server.sendContent("n,t_us,raw\n");

  static char line[1500];
  while (next < end) {
    uint32_t t = total;
    if (t - next > RING_SIZE - 512) next = t - RING_SIZE / 2;   // fell behind: skip (gap shows in n)
    size_t len = 0;
    while (next < end && (int32_t)(t - next) > 0 && len < 1400) {
      uint32_t n = next - n0;
      uint32_t tus = (uint32_t)((uint64_t)n * 1000000ULL / FS_HZ);
      int w = snprintf(line + len, sizeof(line) - len, "%lu,%lu,%u\n",
                       (unsigned long)n, (unsigned long)tus, ring[next & RING_MASK]);
      if (w <= 0) break;
      len += w;
      next++;
    }
    if (len) server.sendContent(line, len);
    else delay(2);
    if (!server.client().connected()) break;
  }
  server.sendContent("");   // end of chunked body
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);

  analogReadResolution(12);
  analogSetPinAttenuation(ADC_PIN, ADC_11db);   // ~0 to 3.1 V range

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 2);
  WiFi.setSleep(false);
  // WiFi.setTxPower(WIFI_POWER_8_5dBm);   // only for C3 SuperMini boards whose AP is unstable at full power
  Serial.printf("AP \"%s\"  IP %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("mDNS: http://%s.local\n", HOSTNAME);
  }

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/d", HTTP_GET, handleData);
  server.on("/log.csv", HTTP_GET, handleCsv);
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();

#if SOC_CPU_CORES_NUM > 1
  xTaskCreatePinnedToCore(samplerTask, "adc", 4096, nullptr, configMAX_PRIORITIES - 2, &samplerHandle, 1);  // S3 / classic: own core
#else
  xTaskCreate(samplerTask, "adc", 4096, nullptr, configMAX_PRIORITIES - 2, &samplerHandle);                 // single-core C3
#endif
  tmr = timerBegin(1000000);                 // 1 MHz tick
  timerAttachInterrupt(tmr, &onTimer);
  timerAlarm(tmr, 1000000 / FS_HZ, true, 0);
}

void loop() {
  server.handleClient();
  delay(1);
}
