/* ============================================================================
   SIAGA-GAS — SIMULASI WOKWI (ESP32)
   Deteksi kebocoran gas LPG dengan dua ambang, katup latching, kipas, beacon,
   dan tombol reset lokal. Logika sama dengan firmware asli
   (siaga_gas_esp32.ino), hanya bagian Wi-Fi/MQTT diganti cetakan Serial.

   Cara pakai: lihat README.md di folder ini.
   ============================================================================ */

#include <Arduino.h>

/* ---------------------------------------------------------------- OPSI ---- */
#define USE_OLED   1     // 1 = pakai OLED SSD1306 128x64 (lib: Adafruit SSD1306)
                         // 0 = tanpa OLED, cukup Serial Monitor
#define USE_DHT    0     // 1 = pakai DHT22 (lib: "DHT sensor library for ESPx")
#define DEMO_FAST  1     // 1 = waktu dipercepat untuk demo (lihat catatan di bawah)
                         // 0 = waktu sama dengan alat asli (60 detik / 3 detik)

#if USE_OLED
  #include <Wire.h>
  #include <Adafruit_GFX.h>
  #include <Adafruit_SSD1306.h>
  Adafruit_SSD1306 oled(128, 64, &Wire, -1);
#endif

#if USE_DHT
  #include "DHTesp.h"
  DHTesp dht;
#endif

/* ---------------------------------------------------------------- PIN ----- */
// Analog (potensiometer = pengganti MQ-6). Semua di ADC1, sama seperti alat asli
const uint8_t PIN_GAS[3]   = {34, 35, 32};   // ruang tabung, manifold, area dryer
const uint8_t PIN_DHT      = 4;
const uint8_t PIN_TAMPER   = 13;             // tombol: ditekan = pintu dibuka / node dilepas
const uint8_t PIN_RESET    = 15;             // tombol reset lokal
const uint8_t PIN_LED_KATUP_TUTUP = 25;      // LED merah  : relay katup "tutup"
const uint8_t PIN_LED_KATUP_BUKA  = 26;      // LED hijau  : relay katup "buka"
const uint8_t PIN_LED_KIPAS       = 27;      // LED biru   : relay kipas buang
const uint8_t PIN_BUZZER          = 33;      // beacon / buzzer

/* ---------------------------------------------------------------- KONSTAN - */
const float LEL_WARN   = 10.0f;
const float LEL_DANGER = 20.0f;
const float LEL_CLEAR  = 5.0f;

const uint16_t SAMPLE_MS      = 2000;   // siklus baca 2 detik
const uint8_t  DEBOUNCE_COUNT = 3;      // 3 sampel berturut sebelum memutuskan

#if DEMO_FAST
  const uint32_t RESET_HOLD_MS = 1500;  // demo: tahan 1,5 detik
  const uint32_t CLEAR_HOLD_MS = 8000;  // demo: aman 8 detik
#else
  const uint32_t RESET_HOLD_MS = 3000;  // alat asli: tahan 3 detik
  const uint32_t CLEAR_HOLD_MS = 60000; // alat asli: aman 60 detik
#endif

const float LEL_PPM   = 18000.0f;   // 1,8 % vol LPG = 100 % LEL
const float SKALA_POT = 50.0f;      // potensiometer penuh = 50 % LEL (2,5x ambang bahaya)

/* ---------------------------------------------------------------- STATE --- */
enum Status { NORMAL, WASPADA, BAHAYA };
const char* namaStatus(Status s) {
  return s == NORMAL ? "NORMAL" : (s == WASPADA ? "WASPADA" : "BAHAYA");
}

struct Kanal {
  uint8_t pin;
  float   lel  = 0;
  float   ppm  = 0;
  bool    fault = false;
  uint8_t over  = 0;      // jumlah sampel berturut >= ambang bahaya
};
Kanal ch[3] = {{PIN_GAS[0]}, {PIN_GAS[1]}, {PIN_GAS[2]}};
const char* namaKanal[3] = {"RUANG TABUNG", "MANIFOLD", "AREA DRYER"};

Status  status_    = NORMAL;
bool    latched    = false;     // terkunci setelah BAHAYA
bool    katupTutup = false;     // true = gas diputus
bool    kipas      = false;
bool    beacon     = false;
bool    tamper     = false;
uint32_t belowClearSince = 0;
uint32_t lastSample = 0;
uint32_t tMulai     = 0;

/* ---------------------------------------------------------------- UTIL ---- */
bool tombolDitahan(uint8_t pin, uint32_t ms) {
  if (digitalRead(pin) != LOW) return false;
  uint32_t t0 = millis();
  while (digitalRead(pin) == LOW) {
    if (millis() - t0 >= ms) return true;
    delay(10);
  }
  return false;
}

void setKipas(bool on) {
  kipas = on;
  digitalWrite(PIN_LED_KIPAS, on ? HIGH : LOW);
}
void setBeacon(bool on) {
  beacon = on;
  if (on) tone(PIN_BUZZER, 2400); else noTone(PIN_BUZZER);
}
// pulsa relay latching: 100 ms, lalu dilepas (tidak ada daya terus-menerus)
void pulsaKatup(bool tutup) {
  if (tutup && !katupTutup) {
    digitalWrite(PIN_LED_KATUP_BUKA, LOW);
    digitalWrite(PIN_LED_KATUP_TUTUP, HIGH);
    delay(100);
    katupTutup = true;
    Serial.println("[AKTUATOR] Relay KATUP-TUTUP diberi pulsa 100 ms -> gas DIPUTUS");
  } else if (!tutup && katupTutup) {
    digitalWrite(PIN_LED_KATUP_TUTUP, LOW);
    digitalWrite(PIN_LED_KATUP_BUKA, HIGH);
    delay(100);
    katupTutup = false;
    Serial.println("[AKTUATOR] Relay KATUP-BUKA diberi pulsa 100 ms -> gas DIBUKA");
  }
}

void applyState(Status s) {
  if (s == status_) return;
  status_ = s;
  if (s == BAHAYA) {
    pulsaKatup(true);
    setKipas(true);
    setBeacon(true);
    latched = true;
    Serial.println("[KEPUTUSAN] >=20 % LEL pada 3 sampel berturut -> BAHAYA, LATCH aktif");
  } else if (s == WASPADA) {
    setKipas(true);
    setBeacon(true);
    Serial.println("[KEPUTUSAN] >=10 % LEL -> WASPADA: kipas & beacon ON, katup tetap terbuka");
  } else {
    setKipas(false);
    setBeacon(false);
    Serial.println("[KEPUTUSAN] Konsentrasi < 5 % LEL -> NORMAL");
  }
}

/* ---------------------------------------------------------------- SENSOR -- */
// Potensiometer menggantikan SELURUH rangkaian depan sensor (MQ-6 + pembagi
// tegangan + ADC). Jadi 0..4095 dipetakan langsung ke 0..50 % LEL.
// Konversi asli Rs -> ppm -> %LEL ada di firmware siaga_gas_esp32.ino.
void readGas() {
  for (uint8_t i = 0; i < 3; i++) {
    uint32_t acc = 0;
    for (uint8_t k = 0; k < 8; k++) acc += analogRead(ch[i].pin);
    float raw = acc / 8.0f;
    // PENTING (keselamatan): hanya pembacaan ~0 V yang dianggap galat (kabel/sensor putus).
    // Pembacaan jenuh (mendekati 4095) TIDAK boleh dianggap galat, karena itu berarti gas
    // sangat tinggi — kalau dianggap galat, alarm justru padam saat bahaya memuncak.
    ch[i].fault = (raw < 4);
    ch[i].lel   = ch[i].fault ? 0 : (raw / 4095.0f) * SKALA_POT;
    ch[i].ppm   = ch[i].lel / 100.0f * LEL_PPM;

    static bool faultLalu[3] = {false, false, false};
    if (ch[i].fault != faultLalu[i]) {
      faultLalu[i] = ch[i].fault;
      if (ch[i].fault) { printf("[GALAT] E1 pada kanal %d (%s): sensor/pemanas putus\n", i + 1, namaKanal[i]); }
      else             { printf("[GALAT] E1 pada kanal %d (%s) pulih\n", i + 1, namaKanal[i]); }
    }
  }
}

/* ---------------------------------------------------------------- CETAK --- */
void cetakHeader() {
  Serial.println();
  Serial.println("==============================================================");
  Serial.println(" SIAGA-GAS — SIMULASI WOKWI (logika = firmware asli)");
  Serial.println(" Putar potensiometer untuk menaikkan kadar gas LPG.");
  Serial.println(" T = tamper | R = reset lokal (tahan) | garis 10% = waspada");
  Serial.println("==============================================================");
  Serial.println(" WAKTU |    TABUNG |  MANIFOLD |     DRYER | MAKS | STATUS  | KATUP | KIPAS | BEACON");
  Serial.println("-------+-----------+-----------+-----------+------+---------+-------+-------+-------");
}

void cetakBaris() {
  float maks = 0;
  for (uint8_t i = 0; i < 3; i++) if (ch[i].lel > maks) maks = ch[i].lel;
  bool adaFault = ch[0].fault || ch[1].fault || ch[2].fault;
  char buf[160];
  snprintf(buf, sizeof(buf),
    " %5lus | %7.1f%% | %7.1f%% | %7.1f%% | %4.1f | %-7s | %-5s | %-5s | %-5s",
    (unsigned long)((millis() - tMulai) / 1000),
    ch[0].lel, ch[1].lel, ch[2].lel, maks,
    adaFault ? "FAULT" : namaStatus(status_),
    katupTutup ? "TUTUP" : "BUKA",
    kipas ? "ON" : "OFF",
    beacon ? "ON" : "OFF");
  Serial.println(buf);
}

#if USE_OLED
void oledUpdate() {
  float maks = 0;
  for (uint8_t i = 0; i < 3; i++) if (ch[i].lel > maks) maks = ch[i].lel;
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);
  oled.print("SIAGA-GAS  ");
  oled.print(namaStatus(status_));
  oled.setCursor(0, 12);
  oled.print("TABUNG  "); oled.print(ch[0].lel, 1); oled.print(" %LEL");
  oled.setCursor(0, 22);
  oled.print("MANIFOLD"); oled.print(" "); oled.print(ch[1].lel, 1); oled.print(" %LEL");
  oled.setCursor(0, 32);
  oled.print("DRYER   "); oled.print(ch[2].lel, 1); oled.print(" %LEL");
  // bar grafik terhadap 40 % LEL
  int w = (int)(maks / 40.0f * 120.0f); if (w > 120) w = 120;
  oled.drawRect(0, 44, 120, 8, SSD1306_WHITE);
  oled.fillRect(1, 45, w, 6, SSD1306_WHITE);
  oled.setCursor(0, 55);
  oled.print("KATUP "); oled.print(katupTutup ? "TUTUP" : "BUKA ");
  oled.print(" KIPAS "); oled.print(kipas ? "ON" : "OFF");
  if (latched) { oled.setCursor(96, 0); oled.print("LOCK"); }
  oled.display();
}
#endif

/* ---------------------------------------------------------------- SETUP --- */
void setup() {
  Serial.begin(115200);
  delay(300);
  for (uint8_t i = 0; i < 3; i++) pinMode(PIN_GAS[i], INPUT);
  pinMode(PIN_TAMPER, INPUT_PULLUP);
  pinMode(PIN_RESET,  INPUT_PULLUP);
  pinMode(PIN_LED_KATUP_TUTUP, OUTPUT);
  pinMode(PIN_LED_KATUP_BUKA,  OUTPUT);
  pinMode(PIN_LED_KIPAS,       OUTPUT);
  pinMode(PIN_BUZZER,          OUTPUT);

  analogReadResolution(12);
#ifdef ADC_11db
  analogSetAttenuation(ADC_11db);      // ESP32 core 2.x
#endif

  // kondisi awal: gas mengalir, tidak ada alarm
  digitalWrite(PIN_LED_KATUP_BUKA, HIGH);
  digitalWrite(PIN_LED_KATUP_TUTUP, LOW);
  setKipas(false);
  setBeacon(false);
  katupTutup = false;

#if USE_DHT
  dht.setup(PIN_DHT, DHTesp::DHT22);
#endif
#if USE_OLED
  Wire.begin(21, 22);
  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("[OLED] gagal inisialisasi — cek kabel SDA/SCL");
  }
  oled.clearDisplay();
  oled.setTextSize(2);
  oled.setCursor(0, 20);
  oled.print("SIAGA");
  oled.setTextSize(1);
  oled.setCursor(0, 44);
  oled.print("GAS  •  siap memantau");
  oled.display();
#endif

  tMulai = millis();
  cetakHeader();
}

/* ---------------------------------------------------------------- LOOP ---- */
void loop() {
  uint32_t now = millis();

  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;

    readGas();

    // ---- tamper: tombol ditekan = pintu tabung dibuka / node dilepas ----
    bool t = (digitalRead(PIN_TAMPER) == LOW);
    if (t != tamper) {
      tamper = t;
      Serial.println(t ? "[TAMPER] pintu ruang tabung dibuka / node dilepas (E5)"
                       : "[TAMPER] kembali normal");
    }

    // ---- dua ambang + debounce 3 sampel (sama seperti firmware) ----
    float maks = 0;
    for (uint8_t i = 0; i < 3; i++) {
      if (ch[i].lel > maks) maks = ch[i].lel;
      if (!ch[i].fault && ch[i].lel >= LEL_DANGER) ch[i].over++;
      else ch[i].over = 0;
    }
    uint8_t overCount = 0;
    for (uint8_t i = 0; i < 3; i++) if (ch[i].over >= DEBOUNCE_COUNT) overCount++;

    if (latched) {
      // terkunci: hanya bisa dibuka lewat reset manual di lokasi
      if (maks < LEL_CLEAR) {
        if (belowClearSince == 0) belowClearSince = now;
      } else {
        belowClearSince = 0;
      }
      status_ = BAHAYA;
      if (belowClearSince && (now - belowClearSince) > CLEAR_HOLD_MS) {
        Serial.println("[RESET] area aman cukup lama — tahan tombol reset di lokasi...");
        if (tombolDitahan(PIN_RESET, RESET_HOLD_MS)) {
          latched = false;
          belowClearSince = 0;
          pulsaKatup(false);
          setBeacon(false);
          setKipas(false);
          status_ = NORMAL;
          Serial.println("[RESET] RESET_MANUAL diterima -> katup dibuka, sistem NORMAL");
        }
      }
    } else if (overCount > 0) {
      applyState(BAHAYA);
    } else if (maks >= LEL_WARN) {
      applyState(WASPADA);
    } else if (status_ == WASPADA && maks < LEL_CLEAR) {
      applyState(NORMAL);
    }

    cetakBaris();
#if USE_OLED
    oledUpdate();
#endif
  }

  // beacon: pola kedip berbeda antara waspada dan bahaya
  if (beacon) {
    static uint32_t lastBlink = 0;
    uint32_t jarak = (status_ == BAHAYA) ? 150 : 600;   // bahaya = lebih cepat
    if (millis() - lastBlink > jarak) {
      lastBlink = millis();
      static bool nyala = false;
      nyala = !nyala;
      if (nyala) tone(PIN_BUZZER, status_ == BAHAYA ? 2800 : 1800);
      else       noTone(PIN_BUZZER);
    }
  }
}
