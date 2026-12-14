# Workspace Guidelines for AI Agents

Selalu baca [CONTEXT.md](./CONTEXT.md) sebelum mengubah arsitektur, konstanta mekanis, pinout, atau protokol komunikasi.

## Aturan Utama Proyek

1. **Ruang Lingkup:** Proyek ini hanya mengendalikan rotasi filter **ND (Variable ND2–ND32)**. Jangan tambahkan logika CPL atau *hill climbing* kecuali diminta secara eksplisit.
2. **Arsitektur ESP32 Dual-Core:**
   - **Core 0:** Khusus WiFi, HTTP server, dan komunikasi dengan OpenCV / HP.
   - **Core 1:** Khusus kontrol stepper 28BYJ-48 (half-step), homing, dan pembacaan sensor AS5600.
   - Pertukaran data antar-core **wajib thread-safe** menggunakan FreeRTOS mutex/queue (hindari race condition pada variabel global mentah).
3. **Keamanan Hardware:**
   - Jangan ubah kecepatan stepper menjadi terlalu cepat untuk 28BYJ-48 (batas aman half-step umumnya ≥ 1.2–2 ms/step, homing lebih lambat).
   - Semua konstanta mekanis (`GEAR_RATIO`, `STEPS_PER_FILTER_DEG`, pinout) harus terpusat di `firmware/include/config.h`.
4. **AS5600:**
   - Pertahankan antarmuka `readAngle()` (dengan *multi-turn unwrapping*) sebagai *ground truth* logging, jangan jadikan feedback wajib di loop kontrol sebelum Pekan 3.
5. **Visi & PID (Python):**
   - Pastikan polaritas error PID konsisten: `luminance` terlalu tinggi → naikkan sudut ND (lebih gelap).
   - Jaga laju loop di kisaran 5–10 Hz dengan gain konservatif (P/PI + anti-windup + deadband).

## Workspace Skills Tersedia

Gunakan skill di `.agents/skills/` sesuai tugas:
- `esp32-firmware`: Build, arsitektur FreeRTOS dual-core, stepper, homing, AS5600.
- `vision-pid-sim`: Pipeline OpenCV, manual exposure lock, simulasi plant ND & tuning PID.
- `hardware-calibration`: Kalibrasi rasio mekanis GT2, uji ULN2003, backlash, dan verifikasi AS5600.
