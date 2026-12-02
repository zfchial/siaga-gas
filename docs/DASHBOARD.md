# Dashboard SIAGA-GAS

Satu berkas `index.html` (HTML + CSS + JS, tanpa build step). Dua sumber data:

1. **Mode simulasi (default)** — data dibangkitkan di browser, mengikuti logika firmware.
   Cocok untuk demo di kelas tanpa membawa alat.
2. **Mode MQTT** — berlangganan ke broker yang sama dengan firmware lewat **WebSocket (WSS)**.

## Panel yang tersedia

| Panel | Isi |
|---|---|
| Banner status | AREA AMAN / WASPADA / BAHAYA + konsentrasi tertinggi |
| 3 kartu kanal | gauge %LEL, ppm, zona A–D, bar terhadap dua ambang |
| Grafik | 120 sampel terakhir (≈2 menit), garis ambang 10 % dan 20 % LEL |
| Status pengaman | katup gas, kipas buang, beacon/buzzer, tamper, RSSI/uptime/kode galat |
| Log kejadian | waktu, jenis kejadian, titik, %LEL, keterangan (maks 120 baris) |
| Panel simulasi | skenario Normal / Bocor kecil / Bocor besar / Tamper + slider manual |
| Koneksi MQTT | URL broker WSS dan prefix topik (disimpan di localStorage) |

## Menyambung ke broker sendiri

1. Buat broker gratis, mis. **HiveMQ Cloud** (TLS, port 8884 untuk WSS) atau **EMQX Cloud**.
2. Pastikan broker mendukung **WebSocket** dan **WSS** (halaman ini HTTPS, jadi `ws://` akan diblokir browser).
3. Isi kolom *Broker (WSS)* + *Topik prefix*, klik **Hubungkan**.
4. Nyalakan ESP32 dengan `MQTT_HOST`/`MQTT_PORT` yang sama → data asli akan menggantikan simulasi.

> Broker publik (`broker.emqx.io`) dipakai sebagai default agar bisa dicoba tanpa mendaftar.
> **Jangan kirim data sensitif** lewat broker publik.

## Uji cepat tanpa hardware (cara paling praktis)

Dashboard → **Bocor besar (24 %)** → tunggu ±3 detik: status BAHAYA, katup TERTUTUP, kipas MENYALA.
Kemudian **Simulasikan Reset Manual** → ditolak selama konsentrasi ≥ 5 % LEL.
Klik **Normal**, tunggu konsentrasi turun, reset lagi → katup TERBUKA. Persis alur firmware.
