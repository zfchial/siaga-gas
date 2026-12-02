/* ============================================================================
   Uji logika SIAGA-GAS tanpa hardware.
   Harness ini menggantikan fungsi Arduino (millis, analogRead, digitalRead)
   dengan versi "waktu maya", lalu menjalankan skenario:
     fase 1: udara bersih          -> harus NORMAL
     fase 2: kebocoran kecil 14 %  -> harus WASPADA (kipas+beacon, katup BUKA)
     fase 3: kebocoran besar 24 %  -> harus BAHAYA (katup TUTUP, latch)
     fase 4: gas hilang + reset    -> harus RESET_MANUAL (katup BUKA lagi)
   Kompilasi:  g++ -std=c++17 -I<stub> sketch.cpp test_logika.cpp -o uji
   ============================================================================ */

#include <Arduino.h>

// fungsi dari sketch.ino
void setup(void);
void loop(void);

// objek I2C tiruan, hanya dipakai saat diuji di PC (bukan di Wokwi/ESP32)
#include <Wire.h>
TwoWire Wire;

// ------------------------------- waktu maya -------------------------------
static uint32_t vnow = 0;
uint32_t millis(void) { return vnow; }
void delay(uint32_t ms) { vnow += ms; }

// ------------------------------- pin & sensor -----------------------------
static int  potRaw[3]      = {120, 120, 120};   // 0..4095  (≈1,5 % LEL)
static bool tombolResetDitekan = false;
static bool tombolTamperDitekan = false;
static int  pinState[64];

SerialT Serial;
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t v) { if (pin < 64) pinState[pin] = v; }
int  digitalRead(uint8_t pin) {
  if (pin == 15) return tombolResetDitekan ? LOW : HIGH;
  if (pin == 13) return tombolTamperDitekan ? LOW : HIGH;
  return HIGH;
}
int  analogRead(uint8_t pin) {
  if (pin == 34) return potRaw[0];
  if (pin == 35) return potRaw[1];
  if (pin == 32) return potRaw[2];
  return 0;
}
void analogReadResolution(int) {}
void analogSetAttenuation(int) {}
void tone(uint8_t, unsigned int) {}
void noTone(uint8_t) {}

// ------------------------------- utilitas ---------------------------------
void setLelSemua(float persen) {          // 50 % LEL = potensiometer penuh
  for (int i = 0; i < 3; i++) potRaw[i] = (int)(persen / 50.0f * 4095.0f);
}
void jalankan(uint32_t detik) {
  uint32_t akhir = vnow + detik * 1000;
  while (vnow < akhir) { loop(); vnow += 10; }
}
bool katupTutup() { return pinState[25] == HIGH; }

int main() {
  setup();

  printf("\n########## FASE 1: udara bersih (1,5 %% LEL) ##########\n");
  setLelSemua(1.5f);
  jalankan(8);

  printf("\n########## FASE 2: kebocoran kecil 14 %% LEL ##########\n");
  setLelSemua(14.0f);
  jalankan(10);

  printf("\n########## FASE 3: kebocoran besar 24 %% LEL ##########\n");
  setLelSemua(24.0f);
  jalankan(12);
  printf(">>> katup tertutup? %s\n", katupTutup() ? "YA (benar)" : "TIDAK (salah)");

  printf("\n########## FASE 3b: reset saat gas masih tinggi (harus DITOLAK) ##########\n");
  tombolResetDitekan = true;
  jalankan(4);
  tombolResetDitekan = false;
  printf(">>> katup masih tertutup? %s\n", katupTutup() ? "YA (benar, reset ditolak)" : "TIDAK (salah)");

  printf("\n########## FASE 4: gas hilang, lalu reset lokal ##########\n");
  setLelSemua(1.5f);
  jalankan(12);                       // tunggu syarat "aman" terpenuhi
  tombolResetDitekan = true;          // tahan tombol
  jalankan(3);
  tombolResetDitekan = false;
  jalankan(2);
  printf(">>> katup terbuka kembali? %s\n", katupTutup() ? "TIDAK (salah)" : "YA (benar, reset diterima)");
  return 0;
}
