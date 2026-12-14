# Folder Eksperimen & Pengujian

Gunakan folder ini untuk menyimpan seluruh data pengukuran, log CSV, dan grafik untuk laporan akhir EL3012:

- `pekan1_simulasi/`: Hasil simulasi step-response PID dari `vision/sim_plant.py` (CSV & grafik).
- `pekan2_kalibrasi/`: Data kalibrasi rasio mekanis (`step/derajat`), uji kecepatan ULN2003, dan pengukuran backlash/slip.
- `pekan3_as5600_pid/`: Log ground truth AS5600 (sudut *unwrapped*) dan hasil tuning PID pada alat nyata.
- `pekan4_integrasi/`: Uji latensi end-to-end (OpenCV -> WiFi -> ESP32 -> Stepper) dan kontrol jarak jauh HP.
- `pekan5_lapangan/`: Pengujian variasi pencahayaan outdoor/indoor untuk laporan akhir.
