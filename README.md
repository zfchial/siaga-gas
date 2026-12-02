# SIAGA-GAS — Firmware & Dashboard

**Sistem Deteksi Dini Kebocoran Gas LPG & Pengaman Otomatis pada Outlet Laundry**
Proyek Individu UTS — Pengantar Rekayasa dan Desain
Daffa Bagas Sukmana (2622023) · Teknik Komputer · Fakultas Teknologi Informasi · Institut Teknologi Batam

Studi kasus: laundry swalayan 24 jam di Ruko Pemda II No. 9, Jl. Suprapto No. 17, Buliang, Batu Aji, Batam —
**4 dryer gas 16 kg** (unit 1A–2B) yang disuplai dari **bank 6 tabung LPG 12 kg (Bright Gas) pada manifold** (regulator ganda, 2 gauge, ± 14 psi), dengan **3 shift × 1 petugas** (24 jam, satu orang per shift).

[![Dashboard](https://img.shields.io/badge/dashboard-live-4da3ff)](https://zfchial.github.io/siaga-gas/)
[![Firmware](https://img.shields.io/badge/firmware-ESP32-30a46c)](#firmware)

---

## 1. Apa isi repositori ini

| Folder | Isi |
|---|---|
| `index.html` | **Dashboard monitoring** (satu berkas, tanpa build step). Bisa dibuka langsung, punya **mode simulasi** sehingga bisa dipakai tanpa hardware. |
| `firmware/siaga_gas_esp32.ino` | Firmware ESP32-WROOM-32: 3 kanal MQ-6, DHT22, tamper switch, dua ambang %LEL, katup latching, kipas, beacon, MQTT/TLS, heartbeat, log LittleFS. |
| `firmware/platformio.ini` | Konfigurasi build PlatformIO (opsional, kalau tidak memakai Arduino IDE). |
| `wokwi/` | **Simulasi lengkap siap jalan**: `sketch.ino` (logika sama dengan firmware, tanpa Wi-Fi), `diagram.json`, `libraries.txt`, OLED, tombol tamper & reset, plus `test_logika.cpp` + hasil uji otomatis. Lihat `wokwi/README.md`. |
| `docs/DASHBOARD.md` | Cara memakai dashboard, topik MQTT, dan cara menyambung ke broker sendiri. |

---

## 2. Coba dashboard (tanpa hardware)

Buka **[zfchial.github.io/siaga-gas](https://zfchial.github.io/siaga-gas/)**.

- Halaman langsung hidup dalam **mode simulasi**: data gas dibangkitkan di browser.
- Klik **“Bocor kecil (12 %)”** → status berubah ke **WASPADA**, kipas menyala, beacon aktif.
- Klik **“Bocor besar (24 %)”** → setelah 3 sampel berturut, status **BAHAYA**, **katup gas ditutup** dan sistem **latch**.
- Klik **“Simulasikan Reset Manual”** saat konsentrasi masih tinggi → **ditolak** (sesuai aturan: harus < 5 % LEL).
  Klik **“Normal”**, tunggu konsentrasi turun, lalu reset → katup dibuka kembali.
- Tombol **“Tamper”** meniru kondisi node dilepas / pintu ruang tabung dibuka.

> Mode simulasi meniru logika firmware yang sebenarnya: debounce 3 sampel, ambang 10 % dan 20 % LEL,
> katup latching, dan latch sampai reset manual. Jadi alur pada laporan bisa didemokan tanpa alat.

---

## 3. Firmware

### 3.1 Rangkaian (pin)

| Fungsi | GPIO | Catatan |
|---|---|---|
| MQ-6 #1 ruang tabung | 34 (ADC1_CH6) | AO → pembagi 10 kΩ / 20 kΩ → 0–3,3 V |
| MQ-6 #2 manifold | 35 (ADC1_CH7) | idem |
| MQ-6 #3 area dryer | 32 (ADC1_CH4) | idem |
| DHT22 | 4 | pull-up 4k7 |
| Tamper switch | 13 | kontak NC ke GND, `INPUT_PULLUP` |
| Relay CH1 → katup (tutup) | 25 | pulsa 100 ms |
| Relay CH2 → katup (buka) | 26 | pulsa 100 ms, polaritas dibalik |
| Relay CH3 → kipas buang | 27 | beban 220 V lewat kontak relay |
| Beacon/buzzer (MOSFET) | 33 | 12 V |
| Tombol reset lokal | 0 (BOOT) | tahan 3 detik |
| LED status | 2 | onboard |

### 3.2 Library

Arduino IDE → *Library Manager*:
- **PubSubClient** (Nick O'Leary)
- **DHT sensor library** (Adafruit) + **Adafruit Unified Sensor**
- **ArduinoJson** (Benoit Blanchon) v6

Board: `ESP32 Dev Module`. Partition default (4 MB with SPIFFS/LittleFS) sudah cukup.

### 3.3 Yang harus diubah sebelum dipakai

1. `WIFI_SSID`, `WIFI_PASS`
2. `MQTT_HOST` / `MQTT_PORT` / `MQTT_USER` / `MQTT_PASS_` (default `broker.emqx.io:1883` untuk uji)
3. `DEVICE_ID` dan `OUTLET_NAME`
4. **Kalibrasi sensor** (bagian penting, lihat 3.4)

### 3.4 Kalibrasi MQ-6 (wajib, sekali per sensor)

1. Nyalakan alat di **udara bersih** (area terbuka, tanpa gas) selama **≥ 180 detik** (warm-up pemanas).
2. Firmware mencetak `[CAL] tabung: R0 = ... ohm` ke Serial. Catat nilainya.
3. Cocokkan dengan pengukuran **detektor gas acuan** pada uji U-01 (laporan bagian F.2). Jika deviasi > ±15 %,
   sesuaikan `CURVE_A` dan `CURVE_B` (kurva log-log `ppm = A · (Rs/R0)^B`) sampai hasilnya cocok.
4. Parameter `R0_FACTOR = 9.83` diambil dari datasheet MQ-6 (Rs/R0 di udara bersih). Untuk batch sensor yang
   berbeda, nilai ini bisa digeser 8–12.

> Sensor MQ-6 **tidak bersertifikat** IEC 60079-29-1. Sistem ini adalah peringatan dini + lapis pengaman kedua,
> bukan pengganti detektor gas bersertifikat. Pernyataan ini juga ada di laporan (bagian F.6).

### 3.5 Kode galat (sama dengan Tabel E.5 laporan)

| Kode | Arti |
|---|---|
| E1 | Pemanas/kabel sensor putus (Rs di luar jangkauan) |
| E2 | Baseline udara bersih tidak valid → perlu kalibrasi |
| E3 | DHT22 gagal → memakai nilai terakhir |
| E4 | Wi-Fi / broker tidak merespons (backoff 2 s → 5 menit) |
| E5 | Tamper: pintu tabung dibuka / node dilepas |
| E6 | Perintah tutup katup tidak terverifikasi (perlu periksa manual) |
| E7 | Watchdog reset berulang |
| E8 | Penyimpanan log (LittleFS) bermasalah |

---

## 4. Simulasi di Wokwi (tanpa hardware)

Folder `wokwi/` berisi simulasi yang **siap tempel** ke wokwi.com:

1. <https://wokwi.com> → **New Project** → **ESP32**
2. Tempel isi `wokwi/sketch.ino` ke tab `sketch.ino`
3. Tempel isi `wokwi/diagram.json` ke tab `diagram.json`
4. Tambahkan library dari `wokwi/libraries.txt` (Adafruit GFX + SSD1306)
5. **Run** — putar potensiometer untuk meniru kenaikan gas

Yang disimulasikan: 3 kanal gas (potensiometer), OLED, LED untuk relay katup tutup/buka,
kipas, beacon/buzzer, tombol tamper (T) dan tombol reset lokal (R).

Logika simulasi identik dengan firmware: dua ambang 10/20 % LEL, debounce 3 sampel,
katup latching (pulsa 100 ms), latch + reset hanya di lokasi. Detail skenario demo,
tabel pin, dan alasan potensiometer dipakai langsung sebagai % LEL ada di
[`wokwi/README.md`](wokwi/README.md).

> Catatan jujur: Wokwi tidak punya jaringan keluar, jadi bagian Wi-Fi/MQTT tidak
> disimulasikan — di firmware asli bagian itu yang mengirim data ke dashboard.

## 4b. Status verifikasi build

| Yang diuji | Hasil |
|---|---|
| `wokwi/sketch.ino` — ESP32 core 4.0.0, OLED aktif | ✅ **348 KB (26 % flash)**, 25 KB RAM |
| `wokwi/sketch.ino` — `USE_OLED 0` | ✅ 312 KB (23 % flash) |
| `firmware/siaga_gas_esp32.ino` — ESP32 core 4.0.0 | ✅ **1.131 KB (86 % flash)**, 50 KB RAM |
| Logika (4 skenario) tanpa hardware | ✅ lihat `wokwi/uji_logika_hasil.txt` |
| Uji manual di wokwi.com (proyek pengguna) | ✅ WASPADA → BAHAYA → katup TUTUP + LATCH |

**Temuan uji yang sudah diperbaiki:** pembacaan sensor yang *jenuh* (mendekati skala penuh) sempat
ditafsirkan sebagai galat E1, sehingga konsentrasi tampil 0 % dan alarm padam saat gas paling tinggi.
Sekarang hanya ~0 V yang dianggap galat; pembacaan jenuh = konsentrasi sangat tinggi (alarm).

Perbaikan yang perlu diketahui (sudah diterapkan di repo):

1. **`esp_task_wdt_init()` berubah di ESP32 core 4.x** — sekarang memakai struct
   `esp_task_wdt_config_t`, bukan `(timeout, panic)`. Kode dibungkus `#if ESP_ARDUINO_VERSION_MAJOR >= 4`
   sehingga **kompatibel dengan core 2.x, 3.x, dan 4.x**.
2. **`publishEvent()` mendeklarasikan nilai default dua kali** (prototipe + definisi) — pada toolchain baru
   ini error `default argument given`. Default kini hanya di prototipe.

Catatan penting: firmware memakai **86 % ruang flash** pada skema partisi default. Kalau nanti menambah fitur,
ganti ke partisi `Huge APP` (3 MB) di Arduino IDE → *Tools → Partition Scheme*.

ArduinoJson **v6 maupun v7** dapat dipakai (kode memakai API `StaticJsonDocument` yang masih tersedia di v7).

## 5. Topik MQTT

Prefix default: `siaga-gas/<DEVICE_ID>` (contoh `siaga-gas/siaga-gas-outlet01`).

| Topik | Arah | Payload |
|---|---|---|
| `.../telemetry` | perangkat → dashboard | `{"ts","state","latched","valve","fan","beacon","tamper","t","rh","err","rssi","uptime","ch":[{"id","ppm","lel","fault"}...]}` |
| `.../event` | perangkat → dashboard | `{"ts","type","state","lel","ch","detail"}` |
| `.../status` | perangkat → dashboard | `{"status":"online"}` + **LWT** `{"status":"offline"}` |
| `.../heartbeat` | perangkat → dashboard | `{"ts","rssi","uptime","err","latched"}` tiap 5 menit |
| `.../cmd` | dashboard → perangkat | `{"cmd":"reboot"}` — **`open_valve` sengaja ditolak** (keselamatan) |

---

## 6. Catatan keselamatan (jangan diubah)

- **Tidak ada perintah “buka katup” dari jauh.** Reset hanya bisa di lokasi: tombol 3 detik, setelah
  konsentrasi < 5 % LEL selama 60 detik. Membuka gas dari balik layar ponsel tanpa memeriksa sumber bocor
  adalah cara paling mudah mengubah alat keselamatan menjadi sumber bahaya.
- **Katup latching normally closed** → tanpa daya tetap tertutup (fail-safe).
- **Pemasangan jalur gas wajib oleh teknisi/agen LPG**; selang existing tidak dipotong (kendala K7 di laporan).
- Uji dengan **tabung butana kecil** (gas korek api) lewat katup mikro ke chamber, jangan pernah membuka tabung 50 kg.

---

## 7. Lisensi

MIT — bebas dipakai untuk pembelajaran. Sitasi bila dipakai dalam laporan:
Sukmana, D. B. (2026). *SIAGA-GAS: Sistem Deteksi Dini Kebocoran Gas LPG dan Pengaman Otomatis pada Outlet Laundry* (Proyek Individu UTS, Institut Teknologi Batam).
