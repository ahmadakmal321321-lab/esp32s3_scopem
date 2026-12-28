#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>

const char* ssid     = "RedmiESP";       // Redmi 9C hotspot name
const char* password = "12345678";       // Hotspot password

IPAddress local_IP(192, 168, 43, 200);
IPAddress gateway(192, 168, 43, 1);
IPAddress subnet(255, 255, 255, 0);

WebServer server(80);
Preferences prefs;

// Verified ESP32-S3-N16R8 Pins
const int PIN_CH1    = 1;  // ADC1_CH0 (Phase R / UH High-Side Gate)
const int PIN_CH2    = 2;  // ADC1_CH1 (Phase Y / VCC)
const int PIN_CH3    = 4;  // ADC1_CH3 (Phase B / 3rd node)
const int PIN_ALERT  = 5;  // Buzzer / Warning LED
const int PIN_RANGE  = 6;  // Potentiometer for Timebase Zoom (GPIO6)
const int PIN_LC_OUT = 7;  // LC tank pulse output
const int PIN_LC_IN  = 8;  // LC tank ring frequency input
const int PIN_BAT    = 9;  // Battery voltage divider sense (x2)

// Calibration & Linear Correction (V = uncalibrated * gain + offset)
struct LinearCal {
  float gain   = 1.000f;
  float offset = 0.000f;
};

LinearCal calCh[3];
float calBias      = 1.550f;
float calScaleHigh = 697.3f;   // 1880k + 2.7k divider
float calScaleLow  = 11.44f;   // 1880k + 180k divider
float calCapNf     = 100.0f;

// Trigger, Alert & Logging Settings
float    trigThresholdV  = 650.0f;
bool     buzzerMuted     = false;
bool     latchAlert      = false;
uint32_t lifetimeSpikes  = 0;
uint32_t sessionSpikes   = 0;
float    maxPeakOverallV = 0.0f;
int      maxPeakCh       = 0;
float    peakHoldV[3]    = {0.0f, 0.0f, 0.0f};

// Multi-Step Auto-Ranging
enum AutoRangeStep { RNG_20V = 0, RNG_50V = 1, RNG_200V = 2, RNG_700V = 3 };
AutoRangeStep currentRange = RNG_700V;
float dynamicFullScaleV = 700.0f;
unsigned long lastRangeSwitchMs = 0;
const unsigned long RANGE_SETTLE_MS = 1000;

// Potentiometer Timebase Zoom
uint32_t scopeDurUs = 40000;
const uint32_t MIN_ZOOM_US = 500;    // Zoom In (60 kHz dead-time & ringing)
const uint32_t MAX_ZOOM_US = 80000;  // Zoom Out (Full 50 Hz cycle)

// Buffers
const int SAMPLES = 250;
int32_t buf1[SAMPLES];
int32_t buf2[SAMPLES];
int32_t buf3[SAMPLES];

float rms1 = 0, vpp1 = 0; int hz1 = 0;
float rms2 = 0, vpp2 = 0; int hz2 = 0;
float rms3 = 0, vpp3 = 0; int hz3 = 0;

int32_t ringRaw[SAMPLES];
int32_t ringAC[SAMPLES];
uint32_t ringDurUs = 2500;
float ringMax = 0, ringMin = 0, ringVpp = 0;
int ringKhz = 0;

int32_t hiRaw[SAMPLES];
int32_t hiAC[SAMPLES];
uint32_t hiDurUs = 2500;
float hiAbs = 0, hiMax = 0, hiMin = 0, hiVpp = 0;
int hiKhz = 0, hiCh = 0;

int32_t uhBuf[SAMPLES];
float uhHighV = 0, uhLowV = 0, uhDuty = 0, uhKhz = 0;
float uhDeadUs = 0.0f;
uint32_t uhDurUs = 2500;

uint32_t lastSpikeMs = 0;
const unsigned long SPIKE_DEBOUNCE_MS = 25UL;

bool alertActive = false;
unsigned long alertStartMs = 0;
const unsigned long ALERT_DURATION_MS = 400UL;

bool apFallbackActive = false;
bool otaAbortFlag = false;
float smoothBatV = 3.80f;
bool batInit = false;

void loadConfig() {
  prefs.begin("scope_cfg", true);
  calBias         = prefs.getFloat("bias", 1.550f);
  calScaleHigh    = prefs.getFloat("shigh", 697.3f);
  calScaleLow     = prefs.getFloat("slow", 11.44f);
  calCapNf        = prefs.getFloat("capnf", 100.0f);
  trigThresholdV  = prefs.getFloat("trigv", 650.0f);
  buzzerMuted     = prefs.getBool("mute", false);
  latchAlert      = prefs.getBool("latch", false);
  lifetimeSpikes  = prefs.getULong("lspk", 0);
  maxPeakOverallV = prefs.getFloat("maxpk", 0.0f);
  maxPeakCh       = prefs.getInt("maxch", 0);

  calCh[0].gain   = prefs.getFloat("g1", 1.0f);
  calCh[0].offset = prefs.getFloat("o1", 0.0f);
  calCh[1].gain   = prefs.getFloat("g2", 1.0f);
  calCh[1].offset = prefs.getFloat("o2", 0.0f);
  calCh[2].gain   = prefs.getFloat("g3", 1.0f);
  calCh[2].offset = prefs.getFloat("o3", 0.0f);
  prefs.end();
}

void saveConfig() {
  prefs.begin("scope_cfg", false);
  prefs.putFloat("bias", calBias);
  prefs.putFloat("shigh", calScaleHigh);
  prefs.putFloat("slow", calScaleLow);
  prefs.putFloat("capnf", calCapNf);
  prefs.putFloat("trigv", trigThresholdV);
  prefs.putBool("mute", buzzerMuted);
  prefs.putBool("latch", latchAlert);
  prefs.putULong("lspk", lifetimeSpikes);
  prefs.putFloat("maxpk", maxPeakOverallV);
  prefs.putInt("maxch", maxPeakCh);

  prefs.putFloat("g1", calCh[0].gain);
  prefs.putFloat("o1", calCh[0].offset);
  prefs.putFloat("g2", calCh[1].gain);
  prefs.putFloat("o2", calCh[1].offset);
  prefs.putFloat("g3", calCh[2].gain);
  prefs.putFloat("o3", calCh[2].offset);
  prefs.end();
}

void updateZoomFromPot() {
  int potVal = analogRead(PIN_RANGE);
  float t = constrain(potVal / 4095.0f, 0.0f, 1.0f);
  float invT = 1.0f - t;
  scopeDurUs = MIN_ZOOM_US + (uint32_t)(invT * invT * (MAX_ZOOM_US - MIN_ZOOM_US));
  if (scopeDurUs < MIN_ZOOM_US) scopeDurUs = MIN_ZOOM_US;
}

inline int32_t pinMvToScopeMv(uint32_t pinMv, int chIdx, bool highScale) {
  float v = pinMv / 1000.0f;
  float sc = highScale ? calScaleHigh : calScaleLow;
  float uncalV = (v - calBias) * sc;
  float corrV = (uncalV * calCh[chIdx].gain) + calCh[chIdx].offset;
  return (int32_t)(corrV * 1000.0f);
}

inline int32_t readChannelScopeMv(int pin, int chIdx, bool highScale) {
  return pinMvToScopeMv(analogReadMilliVolts(pin), chIdx, highScale);
}

void autoScaleRange(int32_t* b1, int32_t* b2, int32_t* b3) {
  int32_t maxAbsMv = 0;
  for (int i = 0; i < SAMPLES; i++) {
    if (abs(b1[i]) > maxAbsMv) maxAbsMv = abs(b1[i]);
    if (abs(b2[i]) > maxAbsMv) maxAbsMv = abs(b2[i]);
    if (abs(b3[i]) > maxAbsMv) maxAbsMv = abs(b3[i]);
  }
  float peakV = maxAbsMv / 1000.0f;

  AutoRangeStep target = RNG_20V;
  if (peakV > 180.0f)      target = RNG_700V;
  else if (peakV > 45.0f)  target = RNG_200V;
  else if (peakV > 16.0f)  target = RNG_50V;

  unsigned long now = millis();
  if (target > currentRange) {
    currentRange = target;
    lastRangeSwitchMs = now;
  } else if (target < currentRange && (now - lastRangeSwitchMs > RANGE_SETTLE_MS)) {
    currentRange = target;
    lastRangeSwitchMs = now;
  }

  switch (currentRange) {
    case RNG_20V:  dynamicFullScaleV = 20.0f;  break;
    case RNG_50V:  dynamicFullScaleV = 50.0f;  break;
    case RNG_200V: dynamicFullScaleV = 200.0f; break;
    case RNG_700V: dynamicFullScaleV = 700.0f; break;
  }
}

int readBatteryPercent(float& outV) {
  long sum = 0;
  for (int i = 0; i < 20; i++) sum += analogReadMilliVolts(PIN_BAT);
  float instV = (sum / 20.0f) * 2.0f / 1000.0f;
  if (!batInit || instV < 2.5f || instV > 4.5f) {
    smoothBatV = instV;
    batInit = true;
  } else {
    smoothBatV = (smoothBatV * 0.80f) + (instV * 0.20f);
  }
  outV = smoothBatV;
  float pct = ((smoothBatV - 3.25f) / (4.18f - 3.25f)) * 100.0f;
  return constrain((int)pct, 0, 100);
}

void recordPeakAndAlert(int chIdx, int32_t mv) {
  float absV = fabsf(mv / 1000.0f);
  if (absV > peakHoldV[chIdx]) peakHoldV[chIdx] = absV;
  if (absV > maxPeakOverallV) {
    maxPeakOverallV = absV;
    maxPeakCh = chIdx + 1;
  }
  if (absV >= trigThresholdV) {
    unsigned long now = millis();
    if (now - lastSpikeMs >= SPIKE_DEBOUNCE_MS) {
      sessionSpikes++;
      lifetimeSpikes++;
      lastSpikeMs = now;
    }
    alertStartMs = now;
    alertActive = true;
    if (!buzzerMuted) digitalWrite(PIN_ALERT, HIGH);
  }
}

void updateAlertState() {
  if (buzzerMuted) {
    digitalWrite(PIN_ALERT, LOW);
    return;
  }
  if (alertActive && !latchAlert && (millis() - alertStartMs >= ALERT_DURATION_MS)) {
    alertActive = false;
    digitalWrite(PIN_ALERT, LOW);
  }
}

void resetHighestData() {
  hiAbs = 0; hiMax = 0; hiMin = 0; hiVpp = 0; hiKhz = 0; hiCh = 0;
  maxPeakOverallV = 0; maxPeakCh = 0;
  peakHoldV[0] = peakHoldV[1] = peakHoldV[2] = 0;
  sessionSpikes = 0;
  memset(hiRaw, 0, sizeof(hiRaw));
  memset(hiAC, 0, sizeof(hiAC));
}

void sendIntArrayChunked(const int32_t* arr, int count) {
  char chunk[512];
  size_t pos = 0;
  chunk[pos++] = '[';
  for (int i = 0; i < count; i++) {
    if (i > 0) chunk[pos++] = ',';
    int n = snprintf(chunk + pos, sizeof(chunk) - pos, "%ld", (long)arr[i]);
    if (n <= 0 || (size_t)n >= sizeof(chunk) - pos) break;
    pos += (size_t)n;
    if (pos >= sizeof(chunk) - 24) {
      server.sendContent(chunk, pos);
      pos = 0;
    }
  }
  chunk[pos++] = ']';
  server.sendContent(chunk, pos);
}

void calcMetrics(int chIdx, int32_t* arr, uint32_t durUs, float& outRms, float& outVpp, int& outHz) {
  double sumSq = 0.0;
  int32_t mx = -5000000, mn = 5000000;
  int rising = 0;
  for (int i = 0; i < SAMPLES; i++) {
    int32_t mv = arr[i];
    double v = mv / 1000.0;
    sumSq += v * v;
    if (mv > mx) mx = mv;
    if (mv < mn) mn = mv;
    recordPeakAndAlert(chIdx, mv);
    if (i > 0 && arr[i - 1] < -1000 && mv >= 1000) rising++;
  }
  outRms = (float)sqrt(sumSq / SAMPLES);
  outVpp = (mx - mn) / 1000.0f;
  outHz  = (durUs > 0) ? (int)((rising * 1000000.0) / durUs) : 0;

  float absMaxV = max(fabsf(mx / 1000.0f), fabsf(mn / 1000.0f));
  if (absMaxV > hiAbs) {
    hiAbs = absMaxV;
    hiMax = mx / 1000.0f;
    hiMin = mn / 1000.0f;
    hiVpp = outVpp;
    hiKhz = outHz / 1000;
    hiCh  = chIdx + 1;
    hiDurUs = durUs;
    memcpy(hiRaw, arr, sizeof(hiRaw));
  }
}

void captureScope(bool highScale) {
  updateZoomFromPot();
  uint32_t stepUs = scopeDurUs / SAMPLES;
  if (stepUs < 2) stepUs = 2;

  unsigned long tStart = micros();
  unsigned long nextT  = tStart;
  for (int i = 0; i < SAMPLES; i++) {
    buf1[i] = readChannelScopeMv(PIN_CH1, 0, highScale);
    buf2[i] = readChannelScopeMv(PIN_CH2, 1, highScale);
    buf3[i] = readChannelScopeMv(PIN_CH3, 2, highScale);
    nextT += stepUs;
    while ((long)(micros() - nextT) < 0) {
      if ((i % 50) == 0) yield();
    }
  }
  uint32_t elapsed = micros() - tStart;
  scopeDurUs = (elapsed > 0) ? elapsed : 1;

  autoScaleRange(buf1, buf2, buf3);
  calcMetrics(0, buf1, scopeDurUs, rms1, vpp1, hz1);
  calcMetrics(1, buf2, scopeDurUs, rms2, vpp2, hz2);
  calcMetrics(2, buf3, scopeDurUs, rms3, vpp3, hz3);
}

void captureRing(int chIdx) {
  int pin = (chIdx == 0) ? PIN_CH1 : ((chIdx == 1) ? PIN_CH2 : PIN_CH3);
  bool hs = (currentRange == RNG_700V);
  unsigned long t0 = micros();
  long sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    ringRaw[i] = readChannelScopeMv(pin, chIdx, hs);
    sum += ringRaw[i];
  }
  ringDurUs = max(1UL, (unsigned long)(micros() - t0));
  long avg = sum / SAMPLES;
  int32_t mx = -5000000, mn = 5000000;
  int crossings = 0;
  for (int i = 0; i < SAMPLES; i++) {
    ringAC[i] = ringRaw[i] - avg;
    if (ringRaw[i] > mx) mx = ringRaw[i];
    if (ringRaw[i] < mn) mn = ringRaw[i];
    if (i > 0 && ringAC[i - 1] < 0 && ringAC[i] >= 0) crossings++;
  }
  ringMax = mx / 1000.0f;
  ringMin = mn / 1000.0f;
  ringVpp = (mx - mn) / 1000.0f;
  ringKhz = (int)((crossings * 1000.0f) / ringDurUs);
}

void captureUHGate() {
  uint32_t rawMv[SAMPLES];
  unsigned long t0 = micros();
  for (int i = 0; i < SAMPLES; i++) rawMv[i] = analogReadMilliVolts(PIN_CH1);
  uhDurUs = max(1UL, (unsigned long)(micros() - t0));

  int32_t mx = -5000000, mn = 5000000;
  for (int i = 0; i < SAMPLES; i++) {
    int32_t v = pinMvToScopeMv(rawMv[i], 0, false);
    uhBuf[i] = v;
    if (v > mx) mx = v;
    if (v < mn) mn = v;
  }
  int32_t mid = (mx + mn) / 2;
  int highCnt = 0, rising = 0;
  for (int i = 0; i < SAMPLES; i++) {
    if (uhBuf[i] > mid) highCnt++;
    if (i > 0 && uhBuf[i - 1] <= mid && uhBuf[i] > mid) rising++;
  }
  uhHighV  = mx / 1000.0f;
  uhLowV   = mn / 1000.0f;
  uhDuty   = (highCnt * 100.0f) / SAMPLES;
  uhKhz    = (rising * 1000.0f) / uhDurUs;
  uhDeadUs = (uhDurUs / (float)SAMPLES) * (SAMPLES - highCnt) / max(1, rising);
}

const char* scopePage = R"rawliteral(
<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>S3 Scope + Potentiometer Zoom</title>
<style>
  body{background:#111;color:#eee;font-family:sans-serif;margin:0;display:flex;min-height:100vh}
  .side{width:176px;background:#1b1b1b;border-right:1px solid #333;padding:8px;display:flex;flex-direction:column;gap:6px;box-sizing:border-box}
  .side button,.side a{background:#2a2a2a;color:#eee;border:1px solid #444;border-radius:6px;padding:7px 6px;font-size:12px;text-align:center;text-decoration:none;cursor:pointer}
  .side button.act{background:#0b6bcb;border-color:#4af;font-weight:bold}
  .side button.hi{border-color:#ff884d;color:#ffb38a}
  .side button.hi.act{background:#b8420b;border-color:#ff9966;color:#fff}
  .side button.uh{border-color:#c678ff;color:#e3b8ff}
  .side button.uh.act{background:#6a21a8;border-color:#d89eff;color:#fff}
  .side button.lc{border-color:#38d9a9;color:#96f2d7}
  .side button.lc.act{background:#0b7285;border-color:#66d9e8;color:#fff}
  .sbox{border-radius:8px;padding:7px;border:2px solid #333;background:#141414}
  .slbl{font-size:10px;opacity:0.85;text-transform:uppercase}
  .sval{font-size:16px;font-weight:900;margin-top:2px}
  .modeBox{border-color:#3a86ff;background:#132036;color:#7cc6fe}
  .batBox{border-color:#2b8a9e;background:#10252a;color:#66d9e8}
  .dtBox{border-color:#9775fa;background:#221533;color:#e3b8ff}
  .spkBox{border-color:#e03131;background:#301414;color:#ff8787}
  .pauseBtn{border-color:#f59f00 !important;background:#2b2106 !important;color:#ffd43b !important;font-weight:900 !important}
  .main{flex:1;padding:8px;text-align:center}
  canvas{background:#000;border:1px solid #444;width:100%;max-width:560px}
  .badge{display:inline-block;padding:3px 8px;border-radius:4px;font-size:11px;font-weight:bold;background:#1d3b2a;color:#6dff9c;margin:0 2px 4px}
  .row{margin:4px 0;font-size:12px;color:#0f8}
  .metrics,.box{display:flex;flex-direction:column;gap:5px;font-size:12px;margin:6px auto;max-width:420px;text-align:left;background:#181818;padding:8px 10px;border:1px solid #2e2e2e;border-radius:6px}
  .box input{width:100%;box-sizing:border-box;background:#222;color:#fff;border:1px solid #444;border-radius:4px;padding:5px;font-size:12px;margin-top:2px}
  .btns{display:flex;gap:6px;margin-top:6px;flex-wrap:wrap}
  .btns button{flex:1;background:#0b6bcb;color:#fff;border:none;border-radius:4px;padding:7px;font-size:12px;font-weight:bold;cursor:pointer}
  .btns button.sec{background:#333;border:1px solid #555}
  .alert{display:none;background:#9e1111;color:#fff;font-size:12px;font-weight:bold;padding:4px 8px;border-radius:4px;margin:4px auto;max-width:560px}
  select,.rst{background:#222;color:#eee;border:1px solid #444;padding:4px 8px;border-radius:4px;font-size:12px}
</style></head>
<body>
<div class="side">
  <div class="sbox modeBox"><div class="slbl">Mode</div><div id="sMode" class="sval">LIVE SCOPE</div></div>
  <div class="sbox batBox"><div class="slbl">Battery</div><div id="sBat" class="sval">--% (--V)</div></div>
  <div class="sbox dtBox"><div class="slbl">Dead Time</div><div id="sDt" class="sval">-- us</div></div>
  <div class="sbox spkBox"><div class="slbl">Spikes</div><div id="sSpikes" class="sval">0</div></div>
  <button id="pauseBtn" class="pauseBtn" onclick="togglePause()">PAUSE</button>
  <button id="t0" class="act" onclick="setTab(0)">Live Scope</button>
  <button id="t1" onclick="setTab(1)">Ringing &amp; Spikes</button>
  <button id="t2" class="hi" onclick="setTab(2)">Highest Spike</button>
  <button id="t3" class="uh" onclick="setTab(3)">UH Gate</button>
  <button id="t4" class="lc" onclick="setTab(4)">Inductance</button>
  <button id="t5" onclick="setTab(5)">Linear Cal</button>
  <a href="/ota" style="color:#4af">OTA Update</a>
</div>
<div class="main">
  <div id="rng" class="badge">AUTO RANGE: ACTIVE</div>
  <div id="al" class="alert">WARNING: Spike / Overvoltage Limit Exceeded!</div>
  <div id="ctrl" style="display:none;margin-bottom:6px;font-size:12px">
    Ch: <select id="ph"><option value="0">CH1</option><option value="1">CH2</option><option value="2">CH3</option></select>
  </div>
  <div id="hiCtrl" style="display:none;margin-bottom:6px">
    <button class="rst" onclick="resetHi()">Reset Peak Hold &amp; Session Spikes</button>
  </div>
  <div id="info" class="row">Live View</div>
  <div id="met" class="metrics"></div>
  <div id="lcBox" class="box" style="display:none">
    <label>Tank Cap (nF): <input id="lcap" type="number" step="0.01" value="100.00"></label>
    <div class="btns"><button onclick="measureL()">Measure L</button></div>
    <div id="lres" style="font-size:14px;font-weight:bold;color:#66d9e8">L: --</div>
  </div>
  <div id="cal" class="box" style="display:none">
    <label>V_BIAS: <input id="cb" type="number" step="0.001"></label>
    <label>SCALE_HIGH: <input id="csh" type="number" step="0.1"></label>
    <label>SCALE_LOW: <input id="csl" type="number" step="0.01"></label>
    <label>CH1 Gain / Offset: <input id="g1" type="number" step="0.0001" value="1.0"><input id="o1" type="number" step="0.1" value="0.0"></label>
    <label>CH2 Gain / Offset: <input id="g2" type="number" step="0.0001" value="1.0"><input id="o2" type="number" step="0.1" value="0.0"></label>
    <label>CH3 Gain / Offset: <input id="g3" type="number" step="0.0001" value="1.0"><input id="o3" type="number" step="0.1" value="0.0"></label>
    <label>Trigger Threshold (V): <input id="trigv" type="number" step="1" value="650"></label>
    <label><input id="mute" type="checkbox"> Mute Buzzer</label>
    <label><input id="latch" type="checkbox"> Latch Alert</label>
    <div class="btns">
      <button onclick="saveCal()">Save to Flash</button>
      <button class="sec" onclick="autoZero()">Auto Zero (0V)</button>
      <button class="sec" onclick="location.href='/csv'">Download CSV</button>
    </div>
    <div id="cmsg" style="font-size:11px;color:#6dff9c"></div>
  </div>
  <canvas id="c" width="560" height="280"></canvas>
</div>
<script>
let tab=0, inflight=false, paused=false;
const modeNames=['LIVE SCOPE','RINGING','HIGHEST','UH GATE','INDUCTANCE','LINEAR CAL'];
const ctx=document.getElementById('c').getContext('2d');

function togglePause(){ paused=!paused; document.getElementById('pauseBtn').textContent=paused?'RESUME':'PAUSE'; }
function setTab(n){
  tab=n; document.getElementById('sMode').textContent=modeNames[n];
  for(let i=0;i<6;i++) document.getElementById('t'+i).className=(i===n)?'act':(i===2?'hi':(i===3?'uh':(i===4?'lc':'')));
  document.getElementById('ctrl').style.display=n===1?'block':'none';
  document.getElementById('hiCtrl').style.display=n===2?'block':'none';
  document.getElementById('met').style.display=n===0?'flex':'none';
  document.getElementById('lcBox').style.display=n===4?'flex':'none';
  document.getElementById('cal').style.display=n===5?'flex':'none';
  document.getElementById('c').style.display=(n>=4)?'none':'inline-block';
  if(n===5) loadCal();
}
function drawGrid(fs, zoomUs, w, h){
  ctx.clearRect(0,0,w,h);
  ctx.strokeStyle='#222'; ctx.lineWidth=1;
  for(let gx=0;gx<=8;gx++){ let x=(gx/8)*w; ctx.beginPath(); ctx.moveTo(x,0); ctx.lineTo(x,h-22); ctx.stroke(); }
  for(let gy=0;gy<=4;gy++){ let y=(gy/4)*(h-22); ctx.beginPath(); ctx.moveTo(0,y); ctx.lineTo(w,y); ctx.stroke(); }
  ctx.fillStyle='#9aa'; ctx.font='10px sans-serif';
  for(let gx=0;gx<=4;gx++){
    let tMs=(zoomUs/1000)*(gx/4);
    let lbl=tMs<1?(tMs*1000).toFixed(0)+'us':tMs.toFixed(1)+'ms';
    ctx.fillText(lbl, (gx/4)*(w-42)+2, h-6);
  }
}
function drawWave(arr,col,fs,w,h){
  ctx.strokeStyle=col; ctx.lineWidth=1.5; ctx.beginPath();
  for(let i=0;i<arr.length;i++){
    let x=(i/(arr.length-1))*w;
    let y=((h-22)/2) - Math.max(-1,Math.min(1,arr[i]/(fs*1000)))*((h-22)/2);
    if(i===0)ctx.moveTo(x,y); else ctx.lineTo(x,y);
  }
  ctx.stroke();
}
async function loadCal(){
  let r=await fetch('/cal'); let d=await r.json();
  cb.value=d.bias; csh.value=d.shigh; csl.value=d.slow;
  g1.value=d.g1; o1.value=d.o1; g2.value=d.g2; o2.value=d.o2; g3.value=d.g3; o3.value=d.o3;
  trigv.value=d.trigv; mute.checked=d.mute; latch.checked=d.latch;
}
async function saveCal(){
  let q=`/cal_set?b=${cb.value}&sh=${csh.value}&sl=${csl.value}&g1=${g1.value}&o1=${o1.value}&g2=${g2.value}&o2=${o2.vhgl
