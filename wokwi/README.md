# Simulasi Wokwi — SIAGA-GAS

Simulasi perangkat **tanpa hardware**: 3 potensiometer menggantikan sensor MQ-6,
LED menggantikan relay, tombol menggantikan switch tamper dan tombol reset lokal.
Logika yang dijalankan **sama dengan firmware asli** (dua ambang, debounce 3 sampel,
katup latching, latch + reset manual).

## 1. Cara paling cepat (tanpa instal apa pun)

1. Buka <https://wokwi.com> → **New Project** → pilih **ESP32**.
2. Klik tab **`sketch.ino`** → hapus isinya → tempel seluruh isi `sketch.ino` dari folder ini.
3. Klik tab **`diagram.json`** → hapus isinya → tempel seluruh isi `diagram.json` dari folder ini.
4. Klik ikon **Library Manager** (buku) → tambahkan baris yang ada di `libraries.txt`
   (paling penting: *Adafruit GFX Library* dan *Adafruit SSD1306*).
5. Klik tombol **▶ Run**. Serial Monitor akan menampilkan tabel pembacaan.

> Tombol **T** = tamper (pintu tabung dibuka / node dilepas).
> Tombol **R** = reset lokal — harus **ditahan** sampai sistem menerima.

## 2. Skenario demo 60 detik

| Langkah | Aksi | Yang harus terlihat |
|---|---|---|
| 1 | Jalankan simulasi | Status `NORMAL`, katup `BUKA`, kipas `OFF` |
| 2 | Putar **pot1** (ruang tabung) sampai ± 14 % LEL | `WASPADA`, kipas + beacon `ON`, katup **tetap** `BUKA` |
| 3 | Naikkan sampai ± 24 % LEL, tunggu 3 sampel (±6 detik) | `BAHAYA`, katup `TUTUP`, `LATCH` aktif, buzzer lebih cepat |
| 4 | Turunkan potensiometer, tekan-tahan **R** | `RESET_MANUAL` → katup `BUKA` lagi |
| 5 | Tekan **T** saat kondisi normal | Muncul `[TAMPER]` (padanan kode galat E5) |

Untuk mencoba penolakan reset: saat status masih `BAHAYA`, tekan-tahan **R** —
sistem akan menolak karena konsentrasi masih ≥ 5 % LEL.

## 3. Pemetaan pin (sesuai `diagram.json`)

| Fungsi | ESP32 | Part Wokwi |
|---|---|---|
| MQ-6 ruang tabung | D34 (ADC1_CH6) | pot1 |
| MQ-6 manifold | D35 (ADC1_CH7) | pot2 |
| MQ-6 area dryer | D32 (ADC1_CH4) | pot3 |
| DHT22 (opsional) | D4 | dht |
| Tamper switch | D13 | btnTamper |
| Tombol reset lokal | D15 | btnReset |
| Relay katup "tutup" | D25 | ledTutup (merah) |
| Relay katup "buka" | D26 | ledBuka (hijau) |
| Relay kipas buang | D27 | ledKipas (biru) |
| Beacon / buzzer | D33 | bz |
| OLED SSD1306 | SDA D21, SCL D22 | oled |

## 4. Kenapa potensiometer langsung memberi % LEL?

Karena potensiometer di sini menggantikan **seluruh rangkaian depan sensor**:
element SnO₂ + pemanas + pembagi tegangan 10 kΩ/20 kΩ + ADC 12 bit.
Jadi 0–4095 dipetakan linear ke 0–50 % LEL (potensiometer penuh = 2,5× ambang bahaya).

Konversi aslinya — `Rs → Rs/R₀ → ppm (kurva log-log) → %LEL` — ada di
`../firmware/siaga_gas_esp32.ino` (`readRs()`, `calibrateBaseline()`, `readGas()`).
Dengan kata lain: **simulasi menguji keputusan dan aktuasi; firmware menguji pengukuran.**
Kalau ditanya dosen, itu jawaban yang tepat.

## 5. Dua sakelar di awal `sketch.ino`

```cpp
#define USE_OLED   1   // 0 = tanpa OLED (kalau library gagal dipasang)
#define USE_DHT    0   // 1 = aktifkan DHT22 (butuh "DHT sensor library for ESPx")
#define DEMO_FAST  1   // 1 = waktu dipercepat (aman 8 detik, tahan 1,5 detik)
                       // 0 = sama dengan alat asli (aman 60 detik, tahan 3 detik)
```

Saat presentasi pakai `DEMO_FAST 1` supaya tidak menunggu 60 detik; saat menjelaskan
ke dosen, sebutkan bahwa nilai aslinya 60 detik / 3 detik dan bisa diubah dengan
mengubah satu baris itu.

## 6. Logika sudah diuji otomatis

`test_logika.cpp` menjalankan 4 fase (normal → bocor kecil → bocor besar → reset)
dengan waktu maya, tanpa hardware. Hasilnya tersimpan di `uji_logika_hasil.txt`:

- ≥10 % LEL → `WASPADA`, kipas & beacon ON, katup **tetap BUKA** ✔
- ≥20 % LEL selama 3 sampel → `BAHAYA`, katup **TUTUP**, latch aktif ✔
- reset saat gas masih tinggi → **ditolak** ✔
- gas hilang + tombol ditahan → `RESET_MANUAL`, katup **BUKA** ✔

Menjalankan ulang (di Linux/macOS, butuh g++):

```bash
# stub Arduino sederhana agar sketch bisa dikompilasi di PC
# (lihat komentar di test_logika.cpp; stub tidak disertakan karena hanya alat bantu uji)
g++ -std=c++17 -I<folder-stub> sketch.ino test_logika.cpp -o uji && ./uji
```

## 7. Catatan penting: pembacaan jenuh bukan galat

Saat potensiometer diputar **mentok maksimum**, ADC membaca 4095. Versi pertama simulasi
menganggap nilai itu sebagai "sensor putus" (E1), sehingga konsentrasi tampil 0 % dan
**alarm padam justru saat gas paling tinggi**. Itu berbahaya, dan sudah diperbaiki:

- Hanya pembacaan ~0 V yang dianggap galat (kabel/pemanas putus).
- Pembacaan mendekati skala penuh diperlakukan sebagai **konsentrasi sangat tinggi**
  (alarm), bukan galat.

Perbaikan yang sama diterapkan pada firmware asli (`readRs()`), karena pada sensor MQ-6
konsentrasi sangat tinggi membuat Rs mengecil dan tegangan keluaran mendekati 5 V —
kondisi yang tidak boleh ditafsirkan sebagai sensor rusak.

> Nilai awal potensiometer di `diagram.json` adalah `15` dari 1023 (≈0,7 % LEL).
> Kalau nilai awal terlalu tinggi (mis. 120 ≈ 5,9 % LEL), setelah alarm sistem sulit
> direset karena syarat "di bawah 5 % LEL" tidak pernah terpenuhi.
