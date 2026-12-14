---
name: esp32-firmware
description: >-
  Panduan membangun, memodifikasi, dan menguji firmware ESP32 dual-core untuk
  pengendali filter ND (28BYJ-48 + ULN2003, FreeRTOS Core 0/Core 1, homing,
  HTTP API, dan stub AS5600). Gunakan skill ini saat mengedit atau meng-compile
  kode di folder firmware/.
---

# ESP32 Firmware Skill (ND Filter Controller)

## Arsitektur Dual-Core

Firmware menggunakan PlatformIO (`arduino` framework di atas ESP-IDF/FreeRTOS):

- **Core 0 (`commsTask`)**: WiFi STA/AP, HTTP REST API (`/api/status`, `/api/target`, `/api/mode`, `/api/home`, `/api/stop`), dan pengiriman perintah ke Core 1 melalui struct state yang dilindungi FreeRTOS mutex.
- **Core 1 (`controlTask`)**: Loop penggerak stepper 28BYJ-48 mode half-step (4096 step/rev), homing lambat ke stop mekanis, dan pembacaan periodik `as5600.readAngle()`.

## Aturan Modifikasi Penting

1. **Konstanta terpusat:** Seluruh pinout, rasio mekanis (`GEAR_RATIO`, `STEPS_PER_FILTER_DEG`), dan batas sudut (`ND_MIN_DEG`, `ND_MAX_DEG`) ada di `firmware/include/config.h`.
2. **Keamanan Stepper 28BYJ-48:**
   - Urutan half-step 8 fase harus benar agar torsi stabil.
   - Interval step normal: `STEP_INTERVAL_US >= 1500` (~666 step/s maks).
   - Interval homing: lebih lambat (`HOMING_STEP_INTERVAL_US >= 3000`) untuk mencegah loncatan gigi saat menyentuh stop mekanis.
   - Matikan 4 pin ULN2003 (`releaseCoils()`) saat idle melewati timeout agar driver dan motor tidak overheat.
3. **AS5600 Ground Truth:**
   - Selama Pekan 1–2, biarkan `USE_AS5600_STUB 1` di `config.h`.
   - Di Pekan 3, set `USE_AS5600_STUB 0` dan pastikan *multi-turn angle unwrapping* berjalan karena poros motor berputar > 360° (~540° untuk 90° cincin filter).

## Perintah Build & Upload

```powershell
cd firmware
pio run
pio run -t upload
pio device monitor -b 115200
```

## Validasi

- Pastikan `pio run` selesai tanpa error maupun warning terkait FreeRTOS/mutex.
- Verifikasi serial monitor menampilkan task berjalan di Core 0 dan Core 1 (`xPortGetCoreID()`).
- Uji endpoint `/api/status` dan `/api/target` menggunakan `Invoke-RestMethod` atau `mobile_ui/index.html`.
