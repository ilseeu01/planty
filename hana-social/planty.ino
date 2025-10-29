// ==== ESP32 Smart Plant (샘플링 ON/OFF만) ====
// - 두 개 토양 수분(ADC1)
// - BH1750 (0x23), AHT20/21 (0x38)
// - 로컬 웹서버: / (대시보드), /api/sensors (JSON), /api/config?sampling=0|1
// - 샘플링 OFF면 센서 읽기/누적광량 적분 정지, 서버는 계속 동작

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <BH1750.h>
#include <Adafruit_AHTX0.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <time.h>

/************ Wi-Fi ************/
const char* WIFI_SSID = "VCL";
const char* WIFI_PASS = "$vcl0722";

/************ 고정 IP 설정 ************/
// 핫스팟(172.20.10.x) 사용 시 설정
IPAddress local_IP(172, 20, 10, 100);      // ESP32 고정 IP
IPAddress gateway(172, 20, 10, 1);         // 핫스팟 게이트웨이
IPAddress subnet(255, 255, 255, 0);        // 서브넷 마스크
IPAddress primaryDNS(8, 8, 8, 8);          // 구글 DNS
IPAddress secondaryDNS(8, 8, 4, 4);        // 구글 보조 DNS

/************ I2C 핀 ************/
#define I2C_SDA 21
#define I2C_SCL 22

/************ 토양 센서(2채널, ADC1) ************/
#define SOIL1_ADC_PIN 34
#define SOIL2_ADC_PIN 35

// --- 버튼 핀 ---
#define BTN_PIN 26


// 센서별 캘리브레이션(네 raw 측정값으로 갱신 권장)
int SOIL1_DRY_RAW = 3100;  // 완전 건조
int SOIL1_WET_RAW = 1500;  // 완전 젖음
int SOIL2_DRY_RAW = 3080;
int SOIL2_WET_RAW = 1490;

/************ 조도/온습도 ************/
BH1750 lightMeter;     // 0x23
Adafruit_AHTX0 aht;    // 0x38

/************ 누적 광량(1시간 평균 기반) ************/
const uint32_t SAMPLE_INTERVAL_MS = 60000UL;  // 1분마다 샘플링
const int SAMPLES_PER_HOUR = 60;              // 1시간당 60개 샘플
unsigned long nextSampleMs = 0;

// 1시간 평균 계산용 버퍼
float luxSamples[60];  // 최대 60개 샘플 저장
int luxSampleCount = 0;

// 24시간 평균 저장 (정시 기준)
float hourlyAverage[24];  // 0~23시까지 각 시간대별 평균

// 7일 누적광량 저장
float dailyTotal[7];      // 0~6일까지 하루 총 광량
int currentDay = 0;       // 0~6 순환
int lastHour = -1;        // 마지막 처리한 시간
int last_yday = -1;       // 날짜 변경 감지용

double luxh_total_7days = 0.0;  // 7일간 누적 합계
double luxh_today = 0.0;        // 오늘 누적광량
double last_lux = NAN;          // 실시간 표시용

/************ 샘플링 ON/OFF (이것만) ************/
Preferences prefs;
bool EN_SAMPLING = true;   // 센서 읽기/적분 on/off (서버는 항상 ON)
unsigned long _btnLastChange = 0;
bool _btnPrev = 0;

/************ 서버 ************/
WebServer server(80);

/************ 유틸 ************/
static inline int soilRawToPercent(int raw, int dryRaw, int wetRaw) {
  if (raw < wetRaw) raw = wetRaw;
  if (raw > dryRaw) raw = dryRaw;
  float pct = 100.0f * (float)(dryRaw - raw) / (float)(dryRaw - wetRaw);
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return (int)(pct + 0.5f);
}

static inline int readADC_Avg(int pin, int n = 8) {
  uint32_t acc = 0;
  for (int i = 0; i < n; i++) { acc += analogRead(pin); delay(2); }
  return (int)(acc / n);
}

int currentYearDay() {
  time_t now = time(nullptr);
  if (now < 100000) return -1; // 시간 미동기화
  struct tm tinfo;
  localtime_r(&now, &tinfo);
  return tinfo.tm_yday;
}

int currentHour() {
  time_t now = time(nullptr);
  if (now < 100000) return -1;
  struct tm tinfo;
  localtime_r(&now, &tinfo);
  return tinfo.tm_hour;  // 0~23
}

void checkMidnightReset() {
  int yday = currentYearDay();
  if (yday < 0) return;
  if (last_yday < 0) last_yday = yday;
  if (yday != last_yday) {
    // 오늘 데이터를 dailyTotal에 저장
    dailyTotal[currentDay] = luxh_today;

    // 다음 날로 이동
    currentDay = (currentDay + 1) % 7;

    // 8일째가 되면 가장 오래된 날 데이터 제거
    luxh_total_7days = 0.0;
    for (int i = 0; i < 7; i++) {
      luxh_total_7days += dailyTotal[i];
    }

    // 오늘 데이터 초기화
    luxh_today = 0.0;
    for (int i = 0; i < 24; i++) {
      hourlyAverage[i] = 0.0;
    }

    last_yday = yday;

    // NVS 저장
    prefs.putDouble("luxh_today", luxh_today);
    prefs.putDouble("luxh_7days", luxh_total_7days);
    prefs.putInt("last_yday", last_yday);
    prefs.putInt("current_day", currentDay);

    Serial.printf("[Integrate] New day → luxh_today reset, 7-day total=%.4f\n", luxh_total_7days);
  }
}

// 1분마다 샘플 수집
void collectLuxSample() {
  float lux = lightMeter.readLightLevel();
  last_lux = lux;  // 실시간 표시용

  // 샘플 버퍼에 추가
  if (luxSampleCount < SAMPLES_PER_HOUR) {
    luxSamples[luxSampleCount] = lux;
    luxSampleCount++;
    Serial.printf("[Sample] lux=%.2f, count=%d/60\n", lux, luxSampleCount);
  }
}

// 정시마다 1시간 평균 계산 및 누적
void processHourlyAverage() {
  int hour = currentHour();
  if (hour < 0) return;

  // 정시가 바뀌었을 때만 처리
  if (hour != lastHour && luxSampleCount > 0) {
    // 1시간 평균 계산
    float sum = 0.0;
    for (int i = 0; i < luxSampleCount; i++) {
      sum += luxSamples[i];
    }
    float avgLux = sum / luxSampleCount;

    // 이전 시간대 인덱스 (현재가 14시면 13시 데이터를 처리)
    int prevHour = (hour == 0) ? 23 : hour - 1;
    hourlyAverage[prevHour] = avgLux;

    // 오늘 누적광량에 추가 (lux·h)
    luxh_today += avgLux;

    // 7일 총 누적 재계산
    luxh_total_7days = luxh_today;
    for (int i = 0; i < 7; i++) {
      if (i != currentDay) {
        luxh_total_7days += dailyTotal[i];
      }
    }

    // NVS 저장
    prefs.putDouble("luxh_today", luxh_today);
    prefs.putDouble("luxh_7days", luxh_total_7days);

    Serial.printf("[Hourly] %02d:00 avg=%.2f lux → today=%.4f, 7days=%.4f\n",
                  prevHour, avgLux, luxh_today, luxh_total_7days);

    // 버퍼 초기화
    luxSampleCount = 0;
    lastHour = hour;
  }
}

// 참고: 태양광 가정 k=54 → DLI(mol m^-2 d^-1) ≈ lux·h * (0.0036 / k)
double estimateDLI_fromLuxHours(double luxh, double k_lux_per_umol = 54.0) {
  return luxh * (0.0036 / k_lux_per_umol);
}

/************ HTML (샘플링 토글만) ************/
const char HTML_PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html>
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>ESP32 Smart Plant</title>
<style>
  body{font-family:system-ui,-apple-system,Segoe UI,Roboto; margin:20px; color:#222}
  .grid{display:grid; gap:12px; grid-template-columns:repeat(auto-fit,minmax(220px,1fr))}
  .card{border:1px solid #ddd; border-radius:12px; padding:16px; box-shadow:0 1px 3px rgba(0,0,0,.06)}
  h1{margin:0 0 12px}
  .val{font-size:28px; font-weight:700}
  .unit{font-size:16px; color:#666}
  footer{margin-top:20px; color:#666; font-size:12px}
</style>
</head>
<body>
  <h1>🌱 ESP32 Smart Plant</h1>
  <div class="grid">
    <div class="card">
      <div>제어</div>
      <p><label><input type="checkbox" id="tSampling"> 센서 읽기(샘플링)</label></p>
      <small>OFF: 센서 읽기/적분 정지, 서버는 계속 동작</small>
    </div>
    <div class="card">
      <div>토양 수분 #1</div>
      <div class="val"><span id="moist1">--</span><span class="unit"> %</span></div>
      <div class="sub"><small>raw: <span id="soil1Raw">--</span></small></div>
    </div>
    <div class="card">
      <div>토양 수분 #2</div>
      <div class="val"><span id="moist2">--</span><span class="unit"> %</span></div>
      <div class="sub"><small>raw: <span id="soil2Raw">--</span></small></div>
    </div>
    <div class="card">
      <div>평균 토양 수분</div>
      <div class="val"><span id="moistAvg">--</span><span class="unit"> %</span></div>
    </div>
    <div class="card">
      <div>조도</div>
      <div class="val"><span id="lux">--</span><span class="unit"> lux</span></div>
      <div class="sub"><small>최근 적분 lux: <span id="lastLux">--</span></small></div>
    </div>
    <div class="card">
      <div>온도</div>
      <div class="val"><span id="temp">--</span><span class="unit"> °C</span></div>
    </div>
    <div class="card">
      <div>습도</div>
      <div class="val"><span id="hum">--</span><span class="unit"> %RH</span></div>
    </div>
    <div class="card">
      <div>누적 광량 (7일간)</div>
      <div class="val"><span id="luxh_total_7days">--</span><span class="unit"> lux·h</span></div>
      <div class="sub"><small>7일 후 자동 초기화</small></div>
    </div>
    <div class="card">
      <div>누적 광량(오늘)</div>
      <div class="val"><span id="luxh_today">--</span><span class="unit"> lux·h</span></div>
      <div class="sub"><small>DLI(태양광): <span id="dli">--</span> mol·m⁻²·d⁻¹</small></div>
    </div>
  </div>
  <footer>
    API: <code>/api/sensors</code> · 설정: <code>/api/config?sampling=0|1</code>
  </footer>
<script>
async function applyToggle(){
  const s = document.getElementById('tSampling').checked ? 1 : 0;
  await fetch(`/api/config?sampling=${s}`, {cache:'no-store'});
}
document.getElementById('tSampling').onchange = applyToggle;

async function refresh(){
  try{
    const res = await fetch('/api/sensors', {cache:'no-store'});
    const j = await res.json();
    document.getElementById('tSampling').checked = !!j.sampling;
    document.getElementById('soil1Raw').textContent = j.soil1_raw ?? '--';
    document.getElementById('moist1').textContent   = j.soil1_moisture_pct ?? '--';
    document.getElementById('soil2Raw').textContent = j.soil2_raw ?? '--';
    document.getElementById('moist2').textContent   = j.soil2_moisture_pct ?? '--';
    document.getElementById('moistAvg').textContent = j.soil_avg_pct ?? '--';
    document.getElementById('lux').textContent      = (j.lux ?? '--');
    document.getElementById('lastLux').textContent  = (j.last_lux ?? '--');
    document.getElementById('temp').textContent     = (j.temp_c ?? '--');
    document.getElementById('hum').textContent      = (j.rh_pct ?? '--');
    document.getElementById('luxh_total_7days').textContent = (j.luxh_total_7days ?? '--');
    document.getElementById('luxh_today').textContent = (j.luxh_today ?? '--');
    document.getElementById('dli').textContent      = (j.dli_today_mol_m2 ?? '--');
  }catch(e){ console.log(e); }
  setTimeout(refresh, 1000);
}
refresh();
</script>
</body>
</html>
)HTML";

/************ 샘플/핸들러 ************/
// 캐시 값(샘플링 OFF 시 마지막 값 유지)
int   g_soil1Raw=0, g_soil2Raw=0, g_soil1Pct=0, g_soil2Pct=0, g_soilAvg=0;
float g_lux=0, g_temp=NAN, g_rh=NAN;

void sampleOnce() {
  // 토양
  g_soil1Raw = readADC_Avg(SOIL1_ADC_PIN);
  g_soil2Raw = readADC_Avg(SOIL2_ADC_PIN);
  g_soil1Pct = soilRawToPercent(g_soil1Raw, SOIL1_DRY_RAW, SOIL1_WET_RAW);
  g_soil2Pct = soilRawToPercent(g_soil2Raw, SOIL2_DRY_RAW, SOIL2_WET_RAW);
  g_soilAvg  = (g_soil1Pct + g_soil2Pct) / 2;

  // 조도/온습도
  g_lux = lightMeter.readLightLevel();
  sensors_event_t hum, temp;
  if (aht.getEvent(&hum, &temp)) {
    g_temp = temp.temperature;
    g_rh   = hum.relative_humidity;
  } else { g_temp = NAN; g_rh = NAN; }
}

void handleRoot(){ server.send_P(200, "text/html; charset=utf-8", HTML_PAGE); }

void handleApi(){
  if (EN_SAMPLING) sampleOnce();   // OFF면 캐시 유지

  double dli_today = estimateDLI_fromLuxHours(luxh_today, 54.0);
  String json = "{";
  json += "\"sampling\":";
  json += (EN_SAMPLING ? "true" : "false"); json += ",";
  json += "\"soil1_raw\":" + String(g_soil1Raw) + ",";
  json += "\"soil1_moisture_pct\":" + String(g_soil1Pct) + ",";
  json += "\"soil2_raw\":" + String(g_soil2Raw) + ",";
  json += "\"soil2_moisture_pct\":" + String(g_soil2Pct) + ",";
  json += "\"soil_avg_pct\":" + String(g_soilAvg) + ",";
  json += "\"lux\":" + String(g_lux, 2) + ",";
  if (!isnan(g_temp) && !isnan(g_rh)) {
    json += "\"temp_c\":" + String(g_temp, 2) + ",";
    json += "\"rh_pct\":" + String(g_rh, 1) + ",";
  } else {
    json += "\"temp_c\":null,\"rh_pct\":null,";
  }
  json += "\"last_lux\":" + String(isnan(last_lux)?-1:last_lux, 2) + ",";
  json += "\"luxh_total_7days\":" + String(luxh_total_7days, 4) + ",";
  json += "\"luxh_today\":" + String(luxh_today, 4) + ",";
  json += "\"dli_today_mol_m2\":" + String(dli_today, 4);
  json += "}";
  server.send(200, "application/json", json);
}

void handleConfig(){
  // /api/config?sampling=0|1
  if (server.hasArg("sampling")) {
    EN_SAMPLING = (server.arg("sampling") == "1");
    prefs.putBool("en_sample", EN_SAMPLING);
    Serial.printf("[Config] Sampling %s\n", EN_SAMPLING ? "ON":"OFF");
  }
  String res = String("{\"sampling\":") + (EN_SAMPLING ? "true" : "false") + "}";
  server.send(200, "application/json", res);
}

/************ 네트워킹/시간 ************/
void connectWiFi(){
  WiFi.mode(WIFI_STA);

  // 고정 IP 설정 (주석 처리하면 자동 IP)
  // if (!WiFi.config(local_IP, gateway, subnet, primaryDNS, secondaryDNS)) {
  //   Serial.println("Static IP 설정 실패!");
  // }

  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Wi-Fi connecting to %s", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(500); Serial.print(".");
    if (millis() - t0 > 20000) { Serial.println("\nWi-Fi timeout. Rebooting..."); ESP.restart(); }
  }
  Serial.printf("\n\n===========================================\n");
  Serial.printf("Wi-Fi 연결 성공!\n");
  Serial.printf("고정 IP 주소: http://%s\n", WiFi.localIP().toString().c_str());
  Serial.printf("===========================================\n\n");

  if (MDNS.begin("plant")) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("🔎 mDNS 시작: http://plant.local/");
  }
}

void syncTime() {
  configTime(9 * 3600, 0, "pool.ntp.org", "time.google.com", "time.nist.gov"); // KST
  Serial.print("Syncing time");
  for (int i=0; i<20; ++i) {
    if (time(nullptr) > 1700000000) { Serial.println("...OK"); return; }
    Serial.print("."); delay(500);
  }
  Serial.println("...failed, continue");
}

// 간단 디바운스 + 눌림 에지 검출
void pollButton() {
  bool v = digitalRead(BTN_PIN);        // INPUT_PULLUP: 미눌림 HIGH, 눌림 LOW
  if (v != _btnPrev && (millis() - _btnLastChange) > 30) {
    _btnLastChange = millis();
    _btnPrev = v;
    if (!v) { // 눌림 에지 (HIGH->LOW)
      EN_SAMPLING = !EN_SAMPLING;
      prefs.putBool("en_sample", EN_SAMPLING); // NVS 저장(옵션)
      Serial.printf("[BTN] Sampling %s\n", EN_SAMPLING ? "ON" : "OFF");
    }
  }
}

/************ SETUP/LOOP ************/
void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n[Boot] Smart Plant (sampling toggle only)");
  pinMode(BTN_PIN, INPUT_PULLUP);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  if (!lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, 0x23, &Wire)) Serial.println("BH1750 not found");
  else Serial.println("BH1750 ready");
  if (!aht.begin(&Wire)) Serial.println("AHTx0 not found");
  else Serial.println("AHTx0 ready");

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  analogSetPinAttenuation(SOIL1_ADC_PIN, ADC_11db);
  analogSetPinAttenuation(SOIL2_ADC_PIN, ADC_11db);

  connectWiFi();
  syncTime();

  prefs.begin("plant", false);
  EN_SAMPLING = prefs.getBool("en_sample", true);
  luxh_total_7days = prefs.getDouble("luxh_7days", 0.0);
  luxh_today  = prefs.getDouble("luxh_today", 0.0);
  last_yday   = prefs.getInt("last_yday", -1);
  currentDay  = prefs.getInt("current_day", 0);

  // 배열 초기화
  for (int i = 0; i < 60; i++) luxSamples[i] = 0.0;
  for (int i = 0; i < 24; i++) hourlyAverage[i] = 0.0;
  for (int i = 0; i < 7; i++) dailyTotal[i] = 0.0;

  luxSampleCount = 0;
  lastHour = currentHour();

  Serial.printf("[NVS] sampling=%s, 7days=%.4f, today=%.4f, yday=%d, day=%d\n",
                EN_SAMPLING ? "ON":"OFF", luxh_total_7days, luxh_today, last_yday, currentDay);

  server.on("/", handleRoot);
  server.on("/api/sensors", handleApi);
  server.on("/api/config", handleConfig);
  server.begin();
  Serial.println("HTTP server started");

  nextSampleMs = millis() + SAMPLE_INTERVAL_MS;  // 1분 후 첫 샘플링
}

void loop() {
  server.handleClient();
  checkMidnightReset();
  pollButton();

  // 샘플링이 ON일 때만 1분마다 샘플 수집
  if (EN_SAMPLING) {
    unsigned long nowMs = millis();
    if ((long)(nowMs - nextSampleMs) >= 0) {
      collectLuxSample();
      nextSampleMs += SAMPLE_INTERVAL_MS;  // 다음 1분 후
    }
  }

  // 정시마다 1시간 평균 계산 (샘플링 상태와 무관하게 체크)
  processHourlyAverage();
}
