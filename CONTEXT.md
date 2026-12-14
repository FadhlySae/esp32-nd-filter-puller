# Project Context — Sistem Pengendali Rotasi Filter ND (EL3012)

Dokumen ini adalah **source of truth** untuk seluruh keputusan teknis, asumsi, risiko, dan status progres proyek. Selalu perbarui dokumen ini ketika parameter hasil kalibrasi (mis. rasio mekanis, gain PID, pinout) berubah.

---

## 1. Identitas Proyek

- **Judul:** Sistem Pengendali Rotasi Filter Optik Kamera (ND) Berbasis Closed-Loop PID dengan ESP32 dan OpenCV
- **Mata Kuliah:** EL3012 Sistem Mikroprosesor
- **Tim:** 2 orang
- **Tujuan:** Memutar cincin filter Variable ND (ND2–ND32) pada lensa kamera secara otomatis dan presisi berdasarkan *luminance* dari *video feed* real-time, dengan dukungan kontrol jarak jauh via HP.
- **Ruang Lingkup:** Fokus pada **ND saja**. Fitur CPL pada filter 2-in-1 dikesampingkan (tidak ada algoritma *hill climbing*).

---

## 2. Arsitektur & Pembagian Tugas

Diagram IPO dan blok *Left-to-Right* sudah final:
- **4 Tahap:** (1) Input/Visi, (2) Kontroler ESP32 Dual-Core, (3) Aktuator/Mekanik, (4) Optik/Sensor.
- **6 Sub-sistem Modular:**
  1. Akuisisi video & ekstraksi *luminance* ROI (OpenCV)
  2. Kontroler PID *outer-loop* (Python host, 5–10 Hz)
  3. Komunikasi WiFi & antarmuka kontrol jarak jauh HP (ESP32 Core 0)
  4. Perencana gerak & driver stepper *inner-loop* (ESP32 Core 1)
  5. Transmisi mekanik pulley GT2 + belt + cincin ND
  6. Sensor posisi AS5600 sebagai *ground truth* evaluasi (opsional / stub)

### Strategi Kontrol
- **Outer Loop (Kamera / OpenCV):**
  - Hitung *luminance* rata-rata ROI (skala `0–255` atau ternormalisasi `0.0–1.0`).
  - `error = lum_target - lum_terukur`
  - Catatan polaritas: jika `lum_terukur > lum_target` (terlalu terang), sudut ND perlu **dinaikkan** (ND lebih gelap, transmisi turun). Jika `lum_terukur < lum_target` (terlalu gelap), sudut ND perlu **diturunkan**. Pastikan tanda gain/error konsisten di kode!
  - Output PID adalah **sudut target cincin ND** (`0.0°` hingga `90.0°`, dapat dikalibrasi ulang).
- **Inner Loop (ESP32 Core 1):**
  - Open-loop step counting (half-step 28BYJ-48, 4096 step per putaran poros motor).
  - Homing ND dilakukan dengan memutar lambat menuju stop mekanis (ND2 / `0°`), lalu menetapkan `current_steps = 0`.
  - Setelah mencapai target, matikan arus koil (`releaseCoils()`) bila motor diam cukup lama untuk mengurangi panas (perlu cek apakah gesekan belt cukup menahan posisi).

---

## 3. Keputusan Teknis Penting

1. **Penguncian Parameter Kamera (WAJIB):**
   - Exposure, ISO, dan White Balance kamera **harus dikunci (manual)**. Jika auto-exposure aktif, kamera akan mengompensasi perubahan filter ND sehingga *closed-loop* menjadi buta / berosilasi tak terkendali.
2. **Frekuensi Loop & Karakteristik PID:**
   - Latensi kamera + pemrosesan OpenCV + transmisi WiFi membatasi laju loop ke **5–10 Hz** (`dt ≈ 0.1–0.2 s`).
   - Gunakan **gain kecil**, dominan **P / PI** (hindari D besar karena noise frame dan kuantisasi step).
   - Terapkan *anti-windup* pada komponen integral dan *deadband* kecil untuk mencegah hunting akibat backlash.
3. **Peran Sensor AS5600:**
   - Belum masuk ke dalam loop kontrol utama.
   - Digunakan sebagai **ground truth** sudut poros untuk analisis akurasi & laporan akhir.
   - Firmware menyediakan antarmuka stub `readAngle()` yang siap diaktifkan di Pekan 3.
4. **Catu Daya Terpisah:**
   - Stepper 28BYJ-48 + ULN2003 ditenagai dari **LM2596 5V terpisah** (bukan pin 5V/3V3 ESP32) untuk mencegah brownout/reset ESP32.
   - **Ground bersama (common GND)** antara LM2596, ULN2003, dan ESP32 wajib terhubung.

---

## 4. Risiko & Hal yang Harus Diverifikasi

| No | Risiko / Isu | Dampak | Mitigasi / Rencana Verifikasi |
| :-: | :--- | :--- | :--- |
| 1 | **Rasio mekanis belum pasti** | Catatan awal (`90° = 1024 half-step`) hanya benar jika rasio 1:1. Dengan pulley GT2 20T (`D_pitch ≈ 12.73 mm`) dan cincin filter ~72mm (`D_outer ≈ 76–78 mm`), rasio mendekati `6:1`, artinya `90°` cincin ≈ **1.5 putaran poros** (~6144 half-step). | **Pekan 2:** Ukur diameter lingkar luar belt terpasang di cincin, hitung rasio teoritis, lalu kalibrasi empiris `STEPS_PER_FILTER_DEG`. |
| 2 | **Multi-turn poros (>360°)** | AS5600 hanya membaca `0°–360°` (12-bit: `0–4095`). Karena poros berputar ~1.5 putaran (540°), nilai akan *wrap-around*. | **Pekan 3:** Implementasikan *angle unwrapping* di `as5600_sensor.cpp` (deteksi loncatan `> ±180°`). |
| 3 | **Alignment magnet AS5600** | Pembacaan sudut non-linear atau error besar jika magnet bukan tipe diametral atau tidak sepusat dengan poros. | Gunakan magnet neodymium **diametral** dan mounting sepusat dengan jarak celah sesuai datasheet (~1–3 mm). |
| 4 | **Backlash gear 28BYJ-48 & belt slip** | Hysteresis saat arah putar berbalik dan drift posisi open-loop. | Gunakan deadband PID, tegangan belt cukup kencang, kecepatan step konservatif, dan ukur error aktual pakai AS5600. |
| 5 | **Exposure kamera gagal terkunci di OS/driver** | Loop tidak stabil saat tes OpenCV. | Verifikasi manual dengan mengubah cahaya / menutup lensa sebagian dan memastikan brightness gambar ikut berubah proporsional. |

---

## 5. Parameter & Konstanta Saat Ini (Placeholder Pekan 1)

Nilai di bawah ini adalah estimasi awal dan **harus diperbarui setelah kalibrasi Pekan 2**:

- `STEPS_PER_MOTOR_REV = 4096` (28BYJ-48 mode half-step)
- `ESTIMATED_GEAR_RATIO = 6.0` (estimasi ~1.5 putaran poros untuk 90° cincin filter)
- `STEPS_PER_FILTER_DEG = (4096 * 6.0) / 360.0 ≈ 68.27`
- `ND_MIN_DEG = 0.0`, `ND_MAX_DEG = 90.0`
- `CONTROL_LOOP_HZ = 5.0` (rentang target 5–10 Hz)
- `DEFAULT_LUM_TARGET = 128.0` (skala 8-bit `0–255`)

---

## 6. Log Progres

- **Pekan 1 (Selesai):**
  - Struktur repository, dokumentasi (`README.md`, `CONTEXT.md`, `LICENSE`, `docs/protocol.md`, `hardware/BOM_and_wiring.md`), dan workspace skills dibuat.
  - Firmware ESP32 dual-core tersedia dalam format PlatformIO (`firmware/`) dan Arduino IDE (`firmware_arduino/nd_filter_esp32/`).
  - Pipeline OpenCV, simulasi plant + PID (`vision/sim_plant.py`), dan dashboard IoT all-in-one `ND-CTRL` (`vision/dashboard_server.py` + `vision/templates/dashboard.html`) terverifikasi berjalan di localhost & HP.
  - Repository publik dipublikasikan ke `https://github.com/FadhlySae/esp32-nd-filter-puller`.
- **Pekan 2 (Sedang Berjalan):**
  - Pengujian ULN2003 + 28BYJ-48 berhasil memutar belt GT2 dan cincin filter 72mm setelah upgrade ke mode **Full-Step 2-phase high torque** (`2048 step/rev`, `STEP_INTERVAL_US = 4500`).
  - Berikutnya: kalibrasi empiris `GEAR_RATIO` / `STEPS_PER_FILTER_DEG` untuk rentang penuh ND2–ND32, uji homing, dan integrasi live video Sony α6400 via Imaging Edge Webcam.
