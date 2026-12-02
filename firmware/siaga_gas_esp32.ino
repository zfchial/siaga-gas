/*
 * ============================================================================
 *  SIAGA-GAS — Firmware Node Pengaman Gas LPG  (ESP32-WROOM-32 DevKit V1)
 *  ---------------------------------------------------------------------------
 *  Proyek Individu UTS — Pengantar Rekayasa dan Desain
 *  Daffa Bagas Sukmana (2622023) — Teknik Komputer, Fakultas Teknologi Informasi
 *  Institut Teknologi Batam
 *
 *  Fungsi:
 *   - Membaca 3 kanal sensor gas MQ-6 (ruang tabung, manifold, area dryer)
 *     + DHT22 (kompensasi suhu/kelembapan) + tamper switch (deteksi alat
 *     dimatikan / pintu ruang tabung dibuka)
 *   - Menghitung konsentrasi dalam % LEL (LEL LPG = 1,8 % vol = 18.000 ppm)
 *   - Logika dua ambang: WASPADA >= 10 % LEL, BAHAYA >= 20 % LEL
 *   - Aktuasi: kipas buang (relay CH3), katup solenoid latching (CH1/CH2),
 *     buzzer + lampu beacon (CH4 via MOSFET)
 *   - LATCH + reset manual di lokasi (tombol 3 detik, hanya bila < 5 % LEL
 *     selama 60 detik)
 *   - Publish MQTT/TLS + heartbeat 5 menit + LWT, buffer event di LittleFS
 *   - Kode galat E1..E8 (lihat tabel E.5 pada laporan)
 *
 *  Board   : ESP32 DevKit V1 (esp32:esp32:esp32)
 *  Library : PubSubClient (Nick O'Leary), DHT sensor library (Adafruit)
 *            + Adafruit Unified Sensor, ArduinoJson (Benoit Blanchon)
 *  Simulasi: lihat folder wokwi/ (Wokwi online, tanpa hardware)
 * ============================================================================
 */

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <DHT.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <esp_task_wdt.h>
#include <time.h>

// ============================== KONFIGURASI =================================
// --- Identitas perangkat -----------------------------------------------------
#define DEVICE_ID      "siaga-gas-outlet01"
#define OUTLET_NAME    "Laundry Swalayan Batu Aji"

// --- Wi-Fi -------------------------------------------------------------------
const char* WIFI_SSID  = "GANTI_SSID";
const char* WIFI_PASS  = "GANTI_PASSWORD";

// --- MQTT --------------------------------------------------------------------
// Gunakan broker yang sama dengan dashboard (default: EMQX public broker).
// Untuk produksi: pakai TLS (port 8883) + kredensial unik per perangkat.
const char* MQTT_HOST   = "broker.emqx.io";
const uint16_t MQTT_PORT = 1883;          // 8883 untuk TLS
const bool     MQTT_TLS  = false;
const char* MQTT_USER   = "";             // kosongkan untuk broker publik
const char* MQTT_PASS_  = "";
#define TOPIC_PREFIX   "siaga-gas/" DEVICE_ID

// --- Pin (lihat Tabel E.2 laporan) ------------------------------------------
#define PIN_MQ6_TABUNG   34   // ADC1_CH6
#define PIN_MQ6_MANIFOLD 35   // ADC1_CH7
#define PIN_MQ6_DRYER    32   // ADC1_CH4
#define PIN_DHT          4
#define PIN_TAMPER       13   // kontak NC, pull-up internal
#define PIN_RELAY_VALVE_A 25  // CH1 -> katup (tutup)
#define PIN_RELAY_VALVE_B 26  // CH2 -> katup (buka, polaritas dibalik)
#define PIN_RELAY_FAN     27  // CH3 -> kipas buang 220 V
#define PIN_MOSFET_BEACON 33  // CH4 -> buzzer + beacon 12 V
#define PIN_BTN_RESET     0   // tombol BOOT dipakai sebagai tombol reset lokal
#define PIN_LED_STATUS    2

// --- Ambang (persen LEL) -----------------------------------------------------
#define LEL_WARN        10.0f
#define LEL_DANGER      20.0f
#define LEL_CLEAR        5.0f
#define LEL_LEAK_PPM  18000.0f      // 1,8 % vol LPG

// --- Waktu -------------------------------------------------------------------
#define SAMPLE_MS          2000     // siklus baca
#define AVG_SAMPLES           5     // rata-rata bergerak
#define DEBOUNCE_COUNT        3     // 3 sampel berturut sebelum keputusan
#define RESET_HOLD_MS      3000     // tahan tombol 3 detik
#define CLEAR_HOLD_MS     60000     // < 5 % LEL harus bertahan 60 detik
#define HEARTBEAT_MS     300000     // 5 menit
#define VALVE_PULSE_MS      100     // pulsa katup latching
#define MQ6_WARMUP_MS    180000     // pemanas MQ-6

// --- Kalibrasi sensor (sesuaikan dengan datasheet & pengukuran) --------------
// Rs = RL * (Vcc - Vout) / Vout
const float VCC_SENSOR  = 5.00f;   // catu pemanas MQ-6
const float RL_OHM      = 10000.0f;
const float R0_FACTOR   = 9.83f;   // Rs/R0 di udara bersih (datasheet MQ-6)
const float CURVE_A     = 1000.0f; // ppm = A * (Rs/R0)^B  → tuning saat uji U-01
const float CURVE_B     = -2.20f;

// ============================== STATE =======================================
enum AlarmState { ST_INIT, ST_NORMAL, ST_WARN, ST_DANGER };
enum ValveState { VALVE_UNKNOWN, VALVE_OPEN, VALVE_CLOSED };

struct Channel {
  const char* id;
  uint8_t     pin;
  float       r0;             // resistansi baseline di udara bersih
  float       buf[AVG_SAMPLES];
  uint8_t     bufIdx;
  float       ppm;
  float       lel;
  uint8_t     over;           // jumlah sampel berturut di atas ambang bahaya
  bool        fault;          // true bila pembacaan di luar jangkauan wajar
};

Channel ch[3] = {
  {"tabung",   PIN_MQ6_TABUNG,   0, {0}, 0, 0, 0, 0, false},
  {"manifold", PIN_MQ6_MANIFOLD, 0, {0}, 0, 0, 0, 0, false},
  {"dryer",    PIN_MQ6_DRYER,    0, {0}, 0, 0, 0, 0, false}
};

DHT dht(PIN_DHT, DHT22);
Preferences prefs;

AlarmState  state        = ST_INIT;
ValveState  valve        = VALVE_UNKNOWN;
bool        fanOn        = false;
bool        beaconOn     = false;
bool        latched      = false;
bool        tamper       = false;
bool        baselineOk   = false;
uint32_t    lastSample   = 0;
uint32_t    lastBeat     = 0;
uint32_t    belowClearSince = 0;
uint32_t    bootMillis   = 0;
float       tempC        = NAN;
float       rhPct        = NAN;
uint16_t    errFlags     = 0;      // bitmask kode galat E1..E8
WiFiClientSecure tlsClient;
WiFiClient       plainClient;
PubSubClient     mqtt;

// ============================== PROTOTIPE ===================================
// (diperlukan karena fungsi saling memanggil sebelum didefinisikan)
float lelMax();
const char* worstChannel();
bool  buttonHeld(uint32_t ms);
void  publishEvent(const char* type, const char* detail = nullptr);
void  publishTelemetry();
void  flushBuffered();

// ============================== UTILITAS ====================================
void setErr(uint8_t code)   { if (code <= 8) errFlags |= (1u << (code - 1)); }
void clearErr(uint8_t code) { if (code <= 8) errFlags &= ~(1u << (code - 1)); }
bool hasErr(uint8_t code)   { return code <= 8 && (errFlags & (1u << (code - 1))); }

const char* alarmName() {
  switch (state) {
    case ST_NORMAL: return "normal";
    case ST_WARN:   return "waspada";
    case ST_DANGER: return "bahaya";
    default:        return "init";
  }
}

void logLine(const String& msg) {
  Serial.println(msg);
  File f = LittleFS.open("/event.log", FILE_APPEND);
  if (!f) { setErr(8); return; }
  f.printf("%lu|%s\n", (unsigned long)(millis() / 1000), msg.c_str());
  f.close();
  // rotasi sederhana: simpan 40 baris terakhir (~)
  if (LittleFS.open("/event.log", FILE_READ).size() > 8000) {
    LittleFS.remove("/event.log.tmp");
    LittleFS.rename("/event.log", "/event.log.tmp");
    File src = LittleFS.open("/event.log.tmp", FILE_READ);
    File dst = LittleFS.open("/event.log", FILE_WRITE);
    int line = 0;
    while (src.available()) {
      String l = src.readStringUntil('\n');
      if (++line > 20) dst.println(l);
    }
    src.close(); dst.close(); LittleFS.remove("/event.log.tmp");
  }
}

// ============================== SENSOR GAS ==================================
float readRs(uint8_t pin, bool& ok) {
  uint32_t acc = 0;
  for (int i = 0; i < 16; i++) { acc += analogRead(pin); delayMicroseconds(200); }
  float vout = (acc / 16.0f) * 3.3f / 4095.0f;      // tegangan di pin ADC (setelah pembagi 10k/20k)
  vout *= 2.0f;                                      // kembalikan ke skala 0..5 V (pembagi 1/2)
  // Hanya ~0 V yang dianggap galat (kabel/pemanas putus). Tegangan mendekati 5 V berarti
  // Rs sangat kecil = konsentrasi gas sangat tinggi; itu harus memicu alarm, bukan E1.
  ok = (vout > 0.03f);
  if (!ok) return 0;
  return RL_OHM * (VCC_SENSOR - vout) / vout;
}

bool calibrateBaseline() {
  for (auto& c : ch) {
    float sum = 0; int n = 0;
    for (int i = 0; i < 32; i++) {
      bool ok; float rs = readRs(c.pin, ok);
      if (ok) { sum += rs; n++; }
      delay(20);
    }
    if (n < 20) { c.fault = true; setErr(2); return false; }
    c.r0 = (sum / n) / R0_FACTOR;
    c.bufIdx = 0;
    for (int i = 0; i < AVG_SAMPLES; i++) c.buf[i] = c.r0 * R0_FACTOR;
    if (c.r0 < 500 || c.r0 > 500000) { c.fault = true; setErr(2); return false; }
    Serial.printf("[CAL] %s: R0 = %.0f ohm\n", c.id, c.r0);
  }
  return true;
}

void readGas() {
  for (auto& c : ch) {
    bool ok;
    float rs = readRs(c.pin, ok);
    if (!ok) {                                   // E1: sensor / pemanas putus
      c.fault = true; setErr(1);
      continue;
    }
    c.fault = false; clearErr(1);
    c.buf[c.bufIdx] = rs;
    c.bufIdx = (c.bufIdx + 1) % AVG_SAMPLES;
    float sum = 0;
    for (int i = 0; i < AVG_SAMPLES; i++) sum += c.buf[i];
    float rsAvg = sum / AVG_SAMPLES;
    float ratio = (c.r0 > 0) ? (rsAvg / c.r0) : 1.0f;
    c.ppm = CURVE_A * powf(ratio, CURVE_B);
    if (c.ppm < 0) c.ppm = 0;
    if (c.ppm > 20000) c.ppm = 20000;
    c.lel = c.ppm / LEL_LEAK_PPM * 100.0f;
  }
}

void readEnv() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (!isnan(t) && !isnan(h)) {
    tempC = t; rhPct = h;                       // E3: nilai terakhir dipakai bila gagal
    clearErr(3);
  } else {
    setErr(3);
  }
}

// ============================== AKTUASI =====================================
void pulseValve(bool close) {
  // Katup latching 2 kabel: polaritas dibalik untuk buka/tutup.
  uint8_t a = close ? PIN_RELAY_VALVE_A : PIN_RELAY_VALVE_B;
  digitalWrite(a, HIGH);
  delay(VALVE_PULSE_MS);
  digitalWrite(a, LOW);
  valve = close ? VALVE_CLOSED : VALVE_OPEN;
  logLine(close ? "VALVE_CLOSED" : "VALVE_OPENED");
}

void setFan(bool on) {
  if (fanOn == on) return;
  fanOn = on;
  digitalWrite(PIN_RELAY_FAN, on ? HIGH : LOW);
  logLine(on ? "FAN_ON" : "FAN_OFF");
}

void setBeacon(const char* mode) {   // "off" | "warn" | "danger"
  beaconOn = strcmp(mode, "off") != 0;
  digitalWrite(PIN_MOSFET_BEACON, beaconOn ? HIGH : LOW);
}

void applyState(AlarmState s) {
  if (s == state) return;
  AlarmState prev = state;
  state = s;
  switch (s) {
    case ST_WARN:
      setFan(true);
      setBeacon("warn");
      logLine("ALARM_WASPADA");
      break;
    case ST_DANGER:
      setFan(true);
      setBeacon("danger");
      pulseValve(true);        // tutup gas
      latched = true;
      logLine("ALARM_BAHAYA");
      break;
    case ST_NORMAL:
      setBeacon("off");
      // kipas dimatikan hanya bila sudah aman
      if (lelMax() < LEL_CLEAR) setFan(false);
      logLine("STATUS_NORMAL");
      break;
    default: break;
  }
  if (prev != s) publishEvent(s == ST_DANGER ? "ALARM_DANGER"
                         : s == ST_WARN   ? "ALARM_WARN" : "RECOVERED");
}

float lelMax() {
  float m = 0;
  for (auto& c : ch) if (!c.fault && c.lel > m) m = c.lel;
  return m;
}

const char* worstChannel() {
  const char* id = ch[0].id; float m = -1;
  for (auto& c : ch) if (c.lel > m) { m = c.lel; id = c.id; }
  return id;
}

// ============================== MQTT ========================================
String topic(const char* suffix) { return String(TOPIC_PREFIX) + "/" + suffix; }

void publishEvent(const char* type, const char* detail) {
  StaticJsonDocument<256> d;
  d["ts"]     = (uint32_t)(millis() / 1000);
  d["type"]   = type;
  d["state"]  = alarmName();
  d["lel"]    = lelMax();
  d["ch"]     = worstChannel();
  if (detail) d["detail"] = detail;
  char buf[256];
  size_t n = serializeJson(d, buf, sizeof(buf));
  if (mqtt.connected()) mqtt.publish(topic("event").c_str(), (const uint8_t*)buf, n, false);
  logLine(String("EVT ") + type);
}

void publishTelemetry() {
  StaticJsonDocument<640> d;
  d["ts"]     = (uint32_t)(millis() / 1000);
  d["device"] = DEVICE_ID;
  d["name"]   = OUTLET_NAME;
  d["state"]  = alarmName();
  d["latched"] = latched;
  d["valve"]  = (valve == VALVE_CLOSED) ? "closed" : (valve == VALVE_OPEN ? "open" : "unknown");
  d["fan"]    = fanOn;
  d["beacon"] = beaconOn;
  d["tamper"] = tamper;
  d["t"]      = isnan(tempC) ? 0 : tempC;
  d["rh"]     = isnan(rhPct) ? 0 : rhPct;
  d["err"]    = errFlags;
  d["rssi"]   = WiFi.RSSI();
  d["uptime"] = (uint32_t)(millis() / 1000);

  JsonArray arr = d.createNestedArray("ch");
  for (auto& c : ch) {
    JsonObject o = arr.createNestedObject();
    o["id"]   = c.id;
    o["ppm"]  = round(c.ppm);
    o["lel"]  = round(c.lel * 10) / 10.0;
    o["fault"] = c.fault;
  }
  char buf[640];
  size_t n = serializeJson(d, buf, sizeof(buf));
  mqtt.publish(topic("telemetry").c_str(), (const uint8_t*)buf, n, false);
}

void onMqttMessage(char* t, byte* payload, unsigned int len) {
  StaticJsonDocument<256> d;
  if (deserializeJson(d, payload, len)) return;
  String ts(t);
  if (ts.endsWith("/cmd")) {
    const char* cmd = d["cmd"] | "";
    // CATATAN KESELAMATAN: tidak ada perintah "buka katup" dari jauh.
    if (strcmp(cmd, "open_valve") == 0) {
      publishEvent("DENIED_REMOTE_OPEN", "reset hanya bisa di lokasi");
      return;
    }
    if (strcmp(cmd, "reboot") == 0) ESP.restart();
  }
}

void mqttConnect() {
  static uint32_t backoff = 2000;
  if (mqtt.connected()) return;
  if (WiFi.status() != WL_CONNECTED) return;
  String cid = String(DEVICE_ID) + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  bool ok;
  if (MQTT_TLS) { tlsClient.setInsecure(); mqtt.setClient(tlsClient); }
  else          { mqtt.setClient(plainClient); }
  // LWT: bila node mati/dimatikan, broker mengumumkan "offline"
  ok = mqtt.connect(cid.c_str(), MQTT_USER, MQTT_PASS_,
                    topic("status").c_str(), 1, true, "{\"status\":\"offline\"}");
  if (ok) {
    backoff = 2000;
    mqtt.publish(topic("status").c_str(), "{\"status\":\"online\"}", true);
    mqtt.subscribe(topic("cmd").c_str());
    logLine("MQTT_CONNECTED");
    flushBuffered();       // kirim ulang event yang tertunda
  } else {
    setErr(4);
    delay(backoff);
    backoff = min(backoff * 2, 300000UL);
  }
}

void flushBuffered() {
  File f = LittleFS.open("/pending.jsonl", FILE_READ);
  if (!f) return;
  int sent = 0;
  while (f.available() && mqtt.connected() && sent < 30) {
    String line = f.readStringUntil('\n');
    if (line.length() > 2) { mqtt.publish(topic("event").c_str(), line.c_str()); sent++; }
  }
  f.close();
  if (sent > 0) { LittleFS.remove("/pending.jsonl"); logLine("BUFFER_FLUSHED"); }
}

// ============================== SETUP / LOOP ================================
void setup() {
  Serial.begin(115200);
  bootMillis = millis();
  pinMode(PIN_RELAY_VALVE_A, OUTPUT); digitalWrite(PIN_RELAY_VALVE_A, LOW);
  pinMode(PIN_RELAY_VALVE_B, OUTPUT); digitalWrite(PIN_RELAY_VALVE_B, LOW);
  pinMode(PIN_RELAY_FAN, OUTPUT);     digitalWrite(PIN_RELAY_FAN, LOW);
  pinMode(PIN_MOSFET_BEACON, OUTPUT); digitalWrite(PIN_MOSFET_BEACON, LOW);
  pinMode(PIN_TAMPER, INPUT_PULLUP);
  pinMode(PIN_BTN_RESET, INPUT_PULLUP);
  pinMode(PIN_LED_STATUS, OUTPUT);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  LittleFS.begin(true);
  prefs.begin("siaga", false);
  dht.begin();

  Serial.println("\n=== SIAGA-GAS ===");
  Serial.printf("Device: %s\n", DEVICE_ID);
  logLine("BOOT");

  // Warm-up pemanas MQ-6 (180 detik) — sensor belum valid sebelum ini
  Serial.println("Warm-up MQ-6 180 s...");
  for (int i = 0; i < 18; i++) { delay(10000); digitalWrite(PIN_LED_STATUS, i % 2); }
  digitalWrite(PIN_LED_STATUS, LOW);

  baselineOk = calibrateBaseline();
  if (!baselineOk) logLine("BASELINE_FAIL");

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(DEVICE_ID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(200);
  Serial.printf("WiFi: %s (RSSI %d)\n", WiFi.status() == WL_CONNECTED ? "OK" : "GAGAL", WiFi.RSSI());

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(768);
  mqttConnect();

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 4
  // ESP32 core 4.x: konfigurasi watchdog memakai struct
  esp_task_wdt_config_t wdtCfg = {};
  wdtCfg.timeout_ms     = 60000;
  wdtCfg.idle_core_mask = 0;
  wdtCfg.trigger_panic  = true;
  esp_task_wdt_init(&wdtCfg);
#else
  // ESP32 core 2.x / 3.x
  esp_task_wdt_init(60, true);
#endif
  esp_task_wdt_add(NULL);

  state = ST_NORMAL;
  lastSample = lastBeat = millis();
}

void loop() {
  esp_task_wdt_reset();
  if (!mqtt.connected()) mqttConnect();

  uint32_t now = millis();

  // ---- sampling 2 detik ----
  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;
    readGas();
    readEnv();

    // --- tamper: kontak NC → LOW berarti pintu dibuka / node dilepas ---
    bool t = (digitalRead(PIN_TAMPER) == LOW);
    if (t != tamper) {
      tamper = t;
      if (t) { setErr(5); publishEvent("TAMPER", "pintu ruang tabung dibuka / node dilepas"); }
      else   { clearErr(5); publishEvent("TAMPER_CLEAR"); }
    }

    // --- logika dua ambang + debounce 3 sampel ---
    float maxLel = lelMax();
    int overCount = 0;
    for (auto& c : ch) {
      if (!c.fault && c.lel >= LEL_DANGER) c.over++; else c.over = 0;
      if (c.over >= DEBOUNCE_COUNT) overCount++;
    }

    if (latched) {
      // terkunci: hanya naik ke normal bila sudah aman cukup lama
      if (maxLel < LEL_CLEAR) {
        if (belowClearSince == 0) belowClearSince = now;
      } else belowClearSince = 0;
      state = ST_DANGER;   // tetap bahaya sampai reset manual
      if (belowClearSince && now - belowClearSince > CLEAR_HOLD_MS && buttonHeld(RESET_HOLD_MS)) {
        latched = false; belowClearSince = 0;
        pulseValve(false);                 // buka gas kembali
        setBeacon("off"); setFan(false);
        state = ST_NORMAL;
        logLine("RESET_MANUAL");
        publishEvent("RESET_MANUAL", "katup dibuka setelah area dinyatakan aman");
      }
    } else if (overCount > 0) {
      applyState(ST_DANGER);
    } else if (maxLel >= LEL_WARN) {
      applyState(ST_WARN);
    } else {
      if (state == ST_WARN && maxLel < LEL_CLEAR) applyState(ST_NORMAL);
      else if (state == ST_INIT) state = ST_NORMAL;
    }

    publishTelemetry();
    digitalWrite(PIN_LED_STATUS, (state == ST_NORMAL) ? HIGH : (millis() % 400 < 200));
  }

  // ---- heartbeat 5 menit ----
  if (now - lastBeat >= HEARTBEAT_MS) {
    lastBeat = now;
    StaticJsonDocument<192> d;
    d["ts"] = (uint32_t)(now / 1000);
    d["status"] = "alive";
    d["rssi"] = WiFi.RSSI();
    d["uptime"] = (uint32_t)(now / 1000);
    d["err"] = errFlags;
    d["latched"] = latched;
    char b[192]; size_t n = serializeJson(d, b, sizeof(b));
    mqtt.publish(topic("heartbeat").c_str(), (const uint8_t*)b, n, false);
  }

  mqtt.loop();
  delay(10);
}

// Tombol reset lokal: tahan selama ms
bool buttonHeld(uint32_t ms) {
  if (digitalRead(PIN_BTN_RESET) != LOW) return false;
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    esp_task_wdt_reset();
    if (digitalRead(PIN_BTN_RESET) != LOW) return false;
    delay(20);
  }
  return true;
}
