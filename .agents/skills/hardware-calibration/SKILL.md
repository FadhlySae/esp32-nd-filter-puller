---
name: hardware-calibration
description: >-
  Prosedur kalibrasi mekanik dan sensor untuk Pekan 2-3: tes ULN2003, pengukuran
  diameter belt GT2 & rasio mekanis (step per derajat filter ND), pengukuran
  backlash/slip, dan verifikasi ground truth AS5600. Gunakan skill ini saat
  melakukan pengujian atau kalibrasi perangkat keras nyata.
---

# Hardware Calibration Skill (Pekan 2–3)

## 1. Cek Catu Daya Sebelum Menyalakan Motor

- Pastikan **LM2596** sudah disetel ke **5.0V** menggunakan multimeter sebelum dihubungkan ke ULN2003.
- Pastikan **GND LM2596**, **GND ULN2003**, dan **GND ESP32** terhubung bersama (*common ground*).
- Jangan pernah menyuplai motor stepper langsung dari pin 5V/3V3 ESP32.

## 2. Kalibrasi Rasio Mekanis (Pulley GT2 20T + Belt 6mm)

1. Pasang belt GT2 6mm melingkar di cincin ND filter 72mm dan pulley 20T.
2. Ukur diameter efektif cincin + belt (`D_filter_mm`).
   - Diameter pitch pulley GT2 20T: `D_pulley_mm = (20 * 2.0) / pi ≈ 12.732 mm`.
   - Rasio teoritis: `R = D_filter_mm / D_pulley_mm` (estimasi awal ≈ `6.0`).
3. Uji empiris:
   - Tandai posisi `0°` (stop ND2) dan `90°` (stop ND32) pada cincin filter.
   - Kirim step bertahap dari `0°` sampai tepat menyentuh `90°`, catat total half-step (`N_90`).
   - Hitung `STEPS_PER_FILTER_DEG = N_90 / 90.0`.
   - Perbarui konstanta di `firmware/include/config.h` dan `CONTEXT.md`.

## 3. Uji Backlash & Belt Slip

- Gerakkan filter `0° -> 45° -> 0°` sebanyak 5 siklus.
- Bandingkan tanda fisik pada cincin filter (dan sudut AS5600) di akhir siklus.
- Jika ada selisih konsisten saat berbalik arah, catat sebagai backlash (°) dan jadikan referensi untuk `DEADBAND` PID.
- Jika posisi bergeser kumulatif, kencangkan tegangan belt atau turunkan kecepatan step.

## 4. Kalibrasi & Verifikasi AS5600 (Pekan 3)

- Pastikan magnet adalah tipe **diametral** dan terpasang sepusat di ujung poros motor.
- Baca status magnet AS5600 (register `0x0B`: MD=1, ML=0, MH=0) untuk memastikan jarak celah optimal.
- Putar motor 2 putaran penuh (8192 half-step) dan pastikan hasil `readAngle()` yang sudah di-*unwrap* meningkat mulus dari `0°` ke `720°` tanpa loncatan.
