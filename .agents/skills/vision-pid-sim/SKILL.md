---
name: vision-pid-sim
description: >-
  Panduan menjalankan dan mengembangkan pipeline visi OpenCV (luminance ROI +
  exposure lock), kontroler PID 5-10 Hz, serta simulasi plant ND di folder
  vision/. Gunakan skill ini saat mengerjakan simulasi, tuning PID, atau
  integrasi kamera OpenCV.
---

# Vision & PID Simulation Skill

## Prinsip Kontrol Loop Luar

1. **Exposure, ISO, dan White Balance HARUS dikunci.** Jika auto-exposure kamera aktif, loop kontrol ND tidak akan konvergen karena kamera melawan perubahan filter.
2. **Konvensi Polaritas:**
   - `error = lum_target - lum_measured`
   - Jika `lum_measured > lum_target` (terlalu terang, `error < 0`), sudut filter ND harus **naik** (transmisi mengecil).
   - Oleh karena itu, pada PID output sudut ND: `u = -PID(error)` atau gunakan `error_nd = lum_measured - lum_target` agar tanda gain `Kp, Ki, Kd >= 0` tetap intuitif.
3. **Rate & Gain:**
   - Laju loop: `5–10 Hz` (`dt = 0.1–0.2 s`).
   - Mulai dari **P / PI dengan gain kecil** (`Kp` rendah, `Ki` sangat kecil, `Kd = 0`).
   - Gunakan *anti-windup* (clamp integrator) dan *deadband* (mis. `±2` sampai `±4` level luminance 8-bit) untuk meredam *hunting* akibat backlash gear.

## Menjalankan Simulasi & Pipeline

```powershell
cd vision
python sim_plant.py --kp 0.25 --ki 0.08 --kd 0.0 --rate 5.0
python vision_pipeline.py --dry-run
```

## Kriteria Validasi

- Pada `sim_plant.py`, respon step terhadap perubahan cahaya ambien harus mencapai steady-state tanpa osilasi tak teredam (overshoot < 15%, steady-state error di dalam deadband).
- Pada `vision_pipeline.py`, verifikasi bahwa menutup sebagian lensa secara manual langsung menurunkan nilai `lum_measured` di HUD (tanda exposure benar-benar terkunci).
- Simpan hasil eksperimen penting (CSV/plot) ke folder `experiments/`.
