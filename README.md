# ESP32 ND Filter Puller (`ND-CTRL`)

**Closed-Loop PID Variable ND2–ND32 Camera Filter Controller with ESP32 Dual-Core, OpenCV, and Live IoT Vision Console.**

[![ESP32](https://img.shields.io/badge/MCU-ESP32%20Dual--Core-E7352C?style=flat-square&logo=espressif&logoColor=white)](firmware/)
[![FreeRTOS](https://img.shields.io/badge/RTOS-FreeRTOS-26262A?style=flat-square)](firmware/src/main.cpp)
[![Python](https://img.shields.io/badge/Vision-OpenCV%20%2B%20Flask-3776AB?style=flat-square&logo=python&logoColor=white)](vision/)
[![License: MIT](https://img.shields.io/badge/License-MIT-E85D22?style=flat-square)](LICENSE)

Built for **EL3012 Microprocessor Systems** (*Institut Teknologi Bandung*, 2-person capstone team).

This system automatically rotates a **72mm Variable ND (ND2–ND32)** camera filter ring using a GT2 focus-puller belt drive to maintain constant image luminance under changing lighting conditions. An OpenCV vision pipeline measures real-time ROI luminance from a hardware-exposure-locked camera (such as a **Sony α6400** or USB webcam), computes target ring angles via a **5–10 Hz PID loop**, and commands an **ESP32 dual-core** stepper controller over WiFi — all monitored and tuned from a responsive **desktop & mobile IoT console**.

> **Scope:** Dedicated to **Variable ND** control (`ND2–ND32`, `0°–90°`). CPL polarization hill-climbing is intentionally excluded.

---

## Highlights

- **ESP32 Dual-Core FreeRTOS Firmware** (`PlatformIO` & `Arduino IDE` ready):
  - **Core 0:** WiFi SoftAP/STA, CORS-enabled HTTP REST API (`/api/status`, `/api/target`, `/api/mode`, `/api/home`, `/api/stop`).
  - **Core 1:** Non-blocking 28BYJ-48 + ULN2003 stepper driver (2-phase full-step high-torque mode or half-step), slow mechanical-stop homing, automatic coil idle release, and multi-turn unwrapped `AS5600` ground-truth logging stub.
  - Thread-safe inter-core state exchange via FreeRTOS mutex.
- **`ND-CTRL` All-in-One IoT Vision Console** ([vision/dashboard_server.py](vision/dashboard_server.py)):
  - Live MJPEG optical viewfinder with Rec. 709 ROI reticle brackets and real-time luminance HUD.
  - Plug-and-play camera switcher (Sony α6400 via Imaging Edge Webcam / HDMI capture card, USB webcam, plus a built-in **Simulated ND Plant Camera** for offline testing).
  - **Offline-first & non-blocking:** Runs smoothly on desktop and phone browsers with zero external CDN dependencies — stays usable even when the ESP32 is disconnected.
  - Interactive radial ND ring gauge (`ND2 · 1.0 EV` → `ND32 · 5.0 EV`), quick ND presets, live PID tuning sliders (`Target`, `Kp`, `Ki`, `Kd`, `Deadband`, `Loop Hz`), and real-time dual oscilloscope charts.
- **Offline Plant & PID Simulator** ([vision/sim_plant.py](vision/sim_plant.py)):
  - Models `cos²` Variable ND2–ND32 optical transmission, stepper slew-rate limit, mechanical backlash, 1-tick WiFi/camera transport delay, and sensor noise, with CSV export & matplotlib plotting.

---

## System Architecture

Four-stage modular architecture (*Input/Vision → Dual-Core Controller → Actuator/Mechanics → Optics/Sensor*):

```mermaid
flowchart LR
    subgraph S1["1. Vision & Outer Loop (Host PC)"]
        CAM["Camera (Exposure / ISO / WB Locked)"] --> ROI["OpenCV Rec. 709 ROI Luminance"]
        ROI --> PID["Discrete PID (5–10 Hz, P/PI + Anti-Windup)"]
    end

    subgraph S2["2. Controller (ESP32 Dual-Core)"]
        CORE0["Core 0: WiFi + HTTP REST API"]
        CORE1["Core 1: Motion Planner & Stepper Loop"]
        CORE0 <-->|"FreeRTOS Mutex"| CORE1
    end

    subgraph S3["3. Actuator & Belt Drive"]
        DRV["ULN2003 + External 5–6V PSU"] --> MOT["28BYJ-48 Stepper"]
        MOT --> BELT["GT2 20T Pulley + 6mm Focus-Puller Belt"]
    end

    subgraph S4["4. Optics & Ground Truth"]
        ND["K&F 72mm Variable ND2–ND32 Ring"]
        ENC["AS5600 12-bit I2C (Multi-Turn Unwrap)"]
    end

    PID -->|"Target Angle (HTTP/JSON)"| CORE0
    UI["ND-CTRL Web Console (PC & Phone)"] <-->|"HTTP / MJPEG"| S1
    UI <-->|"REST API"| CORE0
    CORE1 --> DRV
    BELT --> ND
    ND -.->|"Optical Attenuation"| CAM
    MOT -.->|"Diametral Magnet"| ENC
    ENC -.->|"readAngle() Ground Truth"| CORE1
```

---

## Hardware BOM & Wiring Summary

| Component | Specification | Role |
| :--- | :--- | :--- |
| **Optical Filter** | K&F Concept 2-in-1 CPL + ND2–ND32 C Series (72mm) | Optical plant (`0°–90°` ND travel) |
| **Microcontroller** | ESP32 Dev Module | Dual-core WiFi + stepper controller |
| **Motor & Driver** | 28BYJ-48 (5V) + ULN2003 board | 2-phase full-step (2048/rev) or half-step (4096/rev) |
| **Transmission** | GT2 20T pulley (5mm bore) + 6mm GT2 belt + M3 mount | Focus-puller belt drive (`~6:1` est. ratio) |
| **Position Sensor** | AS5600 (I2C 12-bit) + diametral neodymium magnet | Optional ground truth for accuracy evaluation |
| **Power Supply** | External 5V–6V (LM2596 buck converter) | Dedicated motor rail (**common GND** with ESP32) |

> **Important Wiring Rule:** Never power the 28BYJ-48 from ESP32's `5V`/`3V3` pins. Supply `5V–6V` directly to `ULN2003 5V` and connect `ULN2003 GND ↔ ESP32 GND`.

Full pinout (`GPIO 19, 18, 5, 17` → `IN1–IN4`, `GPIO 21/22` → `AS5600 I2C`) and gear-ratio math are documented in [hardware/BOM_and_wiring.md](hardware/BOM_and_wiring.md).

---

## Quick Start

### 1. Run the `ND-CTRL` IoT Vision Dashboard (PC & Phone)
```powershell
cd vision
pip install -r requirements.txt
python dashboard_server.py
```
- Open **`http://localhost:8000`** on your laptop, or **`http://<LAPTOP-IP>:8000`** on your phone (same WiFi).
- To test without hardware, select **`Simulated ND Camera (Offline Test)`**, switch to **`AUTO (PID Loop)`**, and drag the simulated ambient light slider.

### 2. Run Offline PID Plant Simulation
```powershell
python vision/sim_plant.py --kp 0.22 --ki 0.08 --kd 0.0 --rate 5.0 --plot
```

### 3. Flash ESP32 Firmware

**Option A — Arduino IDE:**
1. Install **ArduinoJson** (v7.x by Benoit Blanchon) via Library Manager.
2. Open [firmware_arduino/nd_filter_esp32/nd_filter_esp32.ino](firmware_arduino/nd_filter_esp32/nd_filter_esp32.ino).
3. Select **ESP32 Dev Module**, upload, and open Serial Monitor at `115200` baud.
4. Connect to WiFi AP **`ND_Filter_ESP32`** (password: `sismik1234`, default IP: `192.168.4.1`).

**Option B — PlatformIO:**
```powershell
cd firmware
pio run -t upload
pio device monitor -b 115200
```

### 4. Using a Sony α6400 (Hardware-Locked Exposure)
1. Install **Sony Imaging Edge Webcam** and close *Imaging Edge Remote* before scanning cameras.
2. On the α6400: set **Ctrl w/ Smartphone → Off**, **USB Connection → PC Remote**, and shoot in **Manual Movie (`M`)** with **Shutter, Aperture, ISO, and White Balance locked** (never Auto, otherwise auto-exposure fights the ND loop).
3. Click **Scan** in `ND-CTRL` and select the α6400 camera index.

---

## Repository Structure

```text
esp32-nd-filter-puller/
├── README.md                              # Project overview & quick start
├── CONTEXT.md                             # Engineering source of truth, risks & calibration log
├── LICENSE                                # MIT License
├── docs/
│   └── protocol.md                        # HTTP/JSON REST API specification
├── firmware/                              # PlatformIO ESP32 dual-core firmware
│   ├── platformio.ini
│   ├── include/                           # config.h, stepper_ctrl.h, as5600_sensor.h, comms.h
│   └── src/                               # main.cpp, stepper_ctrl.cpp, as5600_sensor.cpp, comms.cpp
├── firmware_arduino/
│   └── nd_filter_esp32/                   # Arduino IDE-ready sketch bundle (synced with firmware/)
├── vision/
│   ├── dashboard_server.py                # Flask + OpenCV all-in-one IoT server (MJPEG + PID + ESP32 bridge)
│   ├── templates/dashboard.html           # ND-CTRL responsive desktop & mobile console
│   ├── vision_pipeline.py                 # Standalone OpenCV CLI pipeline
│   ├── pid.py                             # Discrete PID controller (anti-windup, deadband, slew limiter)
│   ├── sim_plant.py                       # Variable ND2–ND32 optical plant simulator
│   └── config.py                          # Centralized vision, PID, and comms settings
├── mobile_ui/
│   └── index.html                         # Lightweight standalone direct-to-ESP32 mobile controller
├── hardware/
│   └── BOM_and_wiring.md                  # Full BOM, wiring table, and GT2 ratio calibration notes
└── experiments/                           # Simulation logs, calibration CSVs & test results
```

---

## Roadmap & Progress

| Week | Milestone | Status |
| :---: | :--- | :--- |
| **1** | Vision pipeline, ND plant & PID simulation, ESP32 dual-core skeleton, REST protocol, `ND-CTRL` IoT dashboard | Completed |
| **2** | ULN2003 + 28BYJ-48 high-torque drive, belt & pulley filter rotation, empirical `STEPS_PER_FILTER_DEG` calibration | In Progress |
| **3** | AS5600 multi-turn unwrap verification (ground truth) & real-hardware PID tuning | Planned |
| **4** | Full Sony α6400 + `ND-CTRL` + ESP32 closed-loop integration & mobile control | Planned |
| **5** | Outdoor/indoor field tests, backlash characterization, and final report | Planned |

---

## License

Released under the [MIT License](LICENSE).
