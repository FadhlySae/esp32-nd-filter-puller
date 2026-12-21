# ESP32 ND Filter Puller (`ND-CTRL`)

**Closed-Loop PID Variable ND2–ND32 Camera Filter Controller for Outdoor Computer Vision — ESP32 Dual-Core FreeRTOS, OpenCV, and Live IoT Vision Console.**

[![ESP32](https://img.shields.io/badge/MCU-ESP32%20Dual--Core-E7352C?style=flat-square&logo=espressif&logoColor=white)](firmware/)
[![FreeRTOS](https://img.shields.io/badge/RTOS-FreeRTOS-26262A?style=flat-square)](firmware/src/main.cpp)
[![Python](https://img.shields.io/badge/Vision-OpenCV%20%2B%20Flask-3776AB?style=flat-square&logo=python&logoColor=white)](vision/)
[![Report](https://img.shields.io/badge/Report-PDF-2A7A62?style=flat-square)](docs/LaporanProyek_Sismik_13224042_13224084.pdf)
[![License: MIT](https://img.shields.io/badge/License-MIT-52B492?style=flat-square)](LICENSE)

> **EL3012 Microprocessor Systems (K03 — Kelompok 09)** · Electrical Engineering, STEI Institut Teknologi Bandung  
> **Authors:** M Agni Aulia Fadhly Saepudin (`13224042`) · Salman Santika A. (`13224084`)

**Links:** [Watch Full Demo Video (Google Drive)](https://drive.google.com/file/d/1Vej_cwy4JI0n77cDWrn_sh7VFfohy7zU/view?usp=drive_link) · [Read Technical Report (PDF)](docs/LaporanProyek_Sismik_13224042_13224084.pdf) · [HTTP REST Protocol](docs/protocol.md) · [Hardware BOM & Wiring](hardware/BOM_and_wiring.md)

---

## Overview

Outdoor computer vision systems face rapid sunlight fluctuations between shade and direct glare. Relying on a camera's built-in **auto-exposure** alters shutter speed (introducing variable motion blur) and ISO gain (increasing sensor noise), which destabilizes downstream feature extraction and object tracking.

This project stabilizes image exposure **optically**: shutter speed, aperture, ISO, and white balance are locked on the camera (tested with a **Sony α6400**), while an OpenCV **Rec. 709 ROI luminance** loop (`5–10 Hz` discrete PI controller) commands an **ESP32 dual-core** stepper puller over WiFi to rotate a **72 mm Variable ND2–ND32** filter ring automatically.

> **Scope:** Dedicated to **Variable ND** attenuation (`ND2–ND32`, `0°–90°`). CPL polarization hill-climbing is intentionally excluded.

---

## System Architecture

Four-stage modular architecture (*Input/Vision → Dual-Core Controller → Actuator/Mechanics → Optics/Sensor*):

![System Architecture Block Diagram](experiments/report_figures/fig_4_2_block_diagram_bw.png)

### ESP32 Dual-Core FreeRTOS & Wireless Topology

- **Core 0 (`commsTask`):** WiFi (STA or SoftAP via gitignored `secrets.h`) + CORS-enabled HTTP REST server (`GET /api/status`, `POST /api/target`, `/api/mode`, `/api/home`, `/api/stop`).
- **Core 1 (`controlTask`):** Non-blocking 28BYJ-48 + ULN2003 driver in **2-phase full-step high-torque mode** (`2048 steps/rev`, `4500 µs/step`, `GEAR_RATIO = 12.0`), slow mechanical-stop homing, automatic 3-second coil idle release, and hardware-abstracted `AS5600` multi-turn unwrapping interface (`USE_AS5600_STUB`).
- **Inter-Core Sync:** Shared `SystemState` protected by a FreeRTOS mutex.

![Dual-Core FreeRTOS and Network Topology](experiments/report_figures/fig_4_3_dualcore_network_bw.png)

---

## Simulation & Experimental Highlights

- **Offline Optical Plant Simulator ([vision/sim_plant.py](vision/sim_plant.py)):** Models the `cos²(θ)` Variable ND2–ND32 transmission curve (`50%` at `0°` to `3.125%` at `90°`), stepper speed limit (`8°/s`), mechanical backlash (`1.2°`), 1-tick transport delay (`5 Hz`), and Gaussian sensor noise. Baseline PI (`Kp = 0.22`, `Ki = 0.08`, `Kd = 0`) achieves stable tracking across `500 → 1200 → 350` outdoor ambient steps with steady-state MAE of `10.52`, `4.84`, and `13.85` (0–255 scale).

![PI Closed-Loop Simulation Response](experiments/report_figures/fig_4_4_sim_response_bw.png)

- **Real Hardware Verification:**
  - Upgrading the 28BYJ-48 from half-step (`4096/rev`) to **2-phase full-step (`2048/rev`, `4500 µs`)** provided the torque required to drive the GT2 belt and 72 mm ND ring smoothly in both directions.
  - Live outdoor tests with a **Sony α6400** (hardware-locked exposure) and the **`ND-CTRL` web console** verified full `0°–90°` manual attenuation sweeps, `AUTO (PID)` recovery from dark `90°` back to target luminance, and real-time disturbance rejection on the browser oscilloscope from both desktop and mobile browsers.
  - **AS5600 Note:** Because the 28BYJ-48 has a single-ended shaft fully occupied by the GT2 20T pulley and the AS5600 requires a precision coaxial diametral magnet mount (`0.5–3 mm` air gap), the sensor was abstracted via `USE_AS5600_STUB` in `config.h` while keeping its full I2C `0x36` driver and multi-turn angle unwrapping ready for future 3D-printed coaxial housings.

---

## Hardware BOM & Wiring Summary

| Component | Specification | Role |
| :--- | :--- | :--- |
| **Optical Filter** | K&F Concept 2-in-1 CPL + ND2–ND32 C Series (72 mm) | Optical plant (`0°–90°` ND rotation) |
| **Microcontroller** | ESP32 Dev Module | Dual-core WiFi + stepper controller |
| **Motor & Driver** | 28BYJ-48 (5 V) + ULN2003 module | 2-phase full-step actuator (`2048 steps/rev`) |
| **Transmission** | GT2 20T pulley (5 mm bore) + 6 mm GT2 belt + M3 mount | Focus-puller belt drive (`GEAR_RATIO = 12.0`) |
| **Position Sensor** | AS5600 (I2C 12-bit) + diametral magnet | Optional ground-truth expansion (`USE_AS5600_STUB`) |
| **Motor Power** | External 5–6 V DC (LM2596 buck converter) | Dedicated motor rail (**common GND** with ESP32) |

> **Wiring Safety Rule:** Never power the 28BYJ-48 from ESP32's `5V`/`3V3` pins. Supply `5–6 V` strictly to `ULN2003 5V` and share **GND only** (`ULN2003 GND ↔ ESP32 GND`).

Detailed pinout (`GPIO 19, 18, 5, 17 → IN1–IN4`; `GPIO 21/22 → AS5600 I2C`) is in [hardware/BOM_and_wiring.md](hardware/BOM_and_wiring.md).

---

## Quick Start

### 1. Run the `ND-CTRL` IoT Vision Console (Desktop & Mobile)
```powershell
cd vision
pip install -r requirements.txt
python dashboard_server.py
```
- Open **`http://localhost:8000`** on your laptop, or **`http://<LAPTOP-IP>:8000`** on your phone (same WiFi network).
- Works **offline even without an ESP32** — select **`Simulated ND Camera (Offline Test)`** and switch to **`AUTO (PID Loop)`** to test closed-loop tuning directly in the browser.

### 2. Run the Offline PID Plant Simulator
```powershell
python vision/sim_plant.py --kp 0.22 --ki 0.08 --kd 0.0 --rate 5.0 --plot
```

### 3. Configure WiFi & Flash ESP32 Firmware
1. Copy [firmware/include/secrets.example.h](firmware/include/secrets.example.h) to `secrets.h` (inside `firmware/include/` for PlatformIO or `firmware_arduino/nd_filter_esp32/` for Arduino IDE) and fill in your 2.4 GHz WiFi SSID/password (`secrets.h` is gitignored). If omitted, the ESP32 falls back to SoftAP mode (`ND_Filter_ESP32` / `sismik1234`, IP `192.168.4.1`).
2. **Arduino IDE:** Install **ArduinoJson v7**, open [firmware_arduino/nd_filter_esp32/nd_filter_esp32.ino](firmware_arduino/nd_filter_esp32/nd_filter_esp32.ino), select **ESP32 Dev Module**, and upload.
3. **PlatformIO:**
   ```powershell
   cd firmware
   pio run -t upload
   pio device monitor -b 115200
   ```

---

## Repository Structure

```text
esp32-nd-filter-puller/
├── README.md                              # Project overview, diagrams & quick start
├── CONTEXT.md                             # Engineering decisions, risks & calibration log
├── LICENSE                                # MIT License
├── docs/
│   ├── LaporanProyek_Sismik_13224042_13224084.pdf  # Full EL3012 project report (PDF)
│   └── protocol.md                        # HTTP/JSON REST API specification
├── firmware/                              # PlatformIO ESP32 dual-core firmware
│   ├── platformio.ini
│   ├── include/                           # config.h, secrets.example.h, stepper_ctrl.h, as5600_sensor.h, comms.h
│   └── src/                               # main.cpp, stepper_ctrl.cpp, as5600_sensor.cpp, comms.cpp
├── firmware_arduino/
│   └── nd_filter_esp32/                   # Arduino IDE-ready sketch bundle
├── vision/
│   ├── dashboard_server.py                # Flask + OpenCV all-in-one server (MJPEG + PID + ESP32 bridge)
│   ├── templates/dashboard.html           # ND-CTRL responsive desktop & mobile console
│   ├── vision_pipeline.py                 # Standalone OpenCV CLI pipeline
│   ├── pid.py                             # Discrete PID controller (anti-windup, deadband, slew limiter)
│   ├── sim_plant.py                       # Variable ND2–ND32 optical plant simulator
│   └── config.py                          # Centralized vision, PID, and comms settings
├── mobile_ui/
│   └── index.html                         # Lightweight standalone direct-to-ESP32 mobile UI
├── hardware/
│   └── BOM_and_wiring.md                  # Full BOM, wiring table, and GT2 ratio notes
└── experiments/
    ├── pekan1_simulasi/baseline_pi.csv    # Baseline PI simulation log
    └── report_figures/                    # 300 DPI monochrome publication diagrams & plots
```

---

## License

Released under the [MIT License](LICENSE).
