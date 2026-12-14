# Sistem Pengendali Rotasi Filter Optik Kamera (ND) Berbasis Closed-Loop PID dengan ESP32 dan OpenCV

Proyek Tugas Besar mata kuliah **EL3012 Sistem Mikroprosesor** (Tim 2 Orang).

Sistem ini memutar cincin filter **Variable ND (ND2–ND32)** pada lensa kamera secara otomatis dan presisi berdasarkan pengukuran *luminance* dari *video feed* real-time menggunakan OpenCV, dilengkapi kontrol jarak jauh via HP melalui WiFi ESP32.

> **Ruang Lingkup:** Fokus pada kontrol filter **ND saja** (CPL dikesampingkan sehingga tidak memerlukan algoritma *hill climbing*).

---

## Arsitektur Sistem

Diagram IPO & blok *Left-to-Right* terdiri dari **4 tahap** dan **6 sub-sistem modular**:

```mermaid
flowchart LR
    subgraph S1["1. Input / Visi (Host PC)"]
        CAM["Kamera (Exposure/ISO/WB Locked)"] --> ROI["OpenCV: Ekstraksi Luminance ROI"]
        ROI --> PID["PID Controller (5–10 Hz)"]
    end

    subgraph S2["2. Kontroler (ESP32 Dual-Core)"]
        CORE0["Core 0: WiFi + HTTP API + UI HP"]
        CORE1["Core 1: Motion Planner & Stepper Loop"]
        CORE0 <-->|"Queue / Mutex"| CORE1
    end

    subgraph S3["3. Aktuator / Mekanik"]
        DRV["Driver ULN2003 + LM2596 5V"] --> MOT["Stepper 28BYJ-48 (Half-Step 4096/rev)"]
        MOT --> BELT["Pulley GT2 20T + Belt GT2 6mm"]
    end

    subgraph S4["4. Optik / Sensor"]
        ND["Cincin Filter ND2–ND32 (72mm)"]
        ENC["AS5600 I2C 12-bit (Ground Truth / Opsional)"]
    end

    PID -->|"Target Sudut (WiFi)"| CORE0
    HP["Kontrol Jarak Jauh (HP)"] <-->|"HTTP / Web UI"| CORE0
    CORE1 --> DRV
    BELT --> ND
    ND -.->|"Umpan Balik Optik"| CAM
    MOT -.->|"Poros + Magnet Diametral"| ENC
    ENC -.->|"readAngle() + Unwrap"| CORE1
```

### Cara Kerja Kontrol
1. **Loop Luar (Kamera / OpenCV):** Mengukur *luminance* rata-rata pada ROI (*Region of Interest*) dengan **exposure, ISO, dan white balance dikunci**.
2. **PID Controller:** Menghitung `error = lum_target - lum_terukur` pada laju **5–10 Hz** (gain kecil, dominan P/PI) dan menghasilkan **sudut target** cincin ND (`0°–90°`).
3. **ESP32 Dual-Core:**
   - **Core 0:** Menangani WiFi, REST API, dan antarmuka kontrol jarak jauh HP.
   - **Core 1:** Menjalankan loop kontrol gerak dan penggerak stepper 28BYJ-48 secara *non-blocking*.
4. **Loop Dalam (Aktuator):** Menghitung jumlah *half-step* secara *open-loop* dari posisi saat ini ke sudut target (homing awal lewat stop mekanis pada kecepatan rendah). Sensor **AS5600** tidak masuk loop kontrol dahulu, melainkan berfungsi sebagai *ground truth* evaluasi laporan.

---

## Struktur Proyek

```text
13224042_TugasBesarSismik/
├── README.md                    # Ringkasan proyek & panduan cepat
├── CONTEXT.md                   # Source of truth: keputusan teknis, risiko, BOM, arsitektur
├── AGENTS.md                    # Panduan untuk AI coding agent di workspace ini
├── .agents/
│   └── skills/                  # Workspace skills (firmware, vision/sim, kalibrasi)
├── docs/
│   └── protocol.md              # Spesifikasi protokol HTTP/JSON (OpenCV <-> ESP32 <-> HP)
├── firmware/                    # Skeleton firmware ESP32 (PlatformIO + FreeRTOS dual-core)
├── vision/                      # Pipeline OpenCV, PID controller, dan simulasi plant ND
├── mobile_ui/                   # Web UI responsif untuk kontrol jarak jauh via HP
├── hardware/                    # BOM lengkap, skematik wiring, catatan rasio mekanis
└── experiments/                 # Log CSV, grafik simulasi, dan hasil pengujian Pekan 2–5
```

---

## Perangkat Keras (BOM Ringkas)

| Komponen | Spesifikasi | Catatan |
| :--- | :--- | :--- |
| Filter Optik | K&F Concept 2in1 CPL + ND2–ND32 C Series 72mm | Fokus rentang ND (~90°) |
| Motor & Driver | Stepper 28BYJ-48 5V + ULN2003 | Mode half-step (4096 step/putaran poros) |
| Transmisi | GT2 Pulley 20T (bore 5mm) + Belt GT2 6mm + Baut/Mur M3 | Konsep *focus puller* |
| Kontroler | ESP32 Dev Module | Dual-core FreeRTOS |
| Sensor Posisi | AS5600 (I2C 12-bit) + magnet neodymium diametral | Opsional (*ground truth*), butuh *angle unwrapping* |
| Catu Daya | Buck Converter LM2596 5V terpisah | Wajib *common ground* dengan ESP32 |

Detail lengkap wiring dan pinout tersedia di [hardware/BOM_and_wiring.md](hardware/BOM_and_wiring.md).

---

## Panduan Mulai Cepat (Pekan 1)

### 1. Simulasi Plant & PID (Python)
```powershell
cd vision
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python sim_plant.py
```

### 2. Pipeline Visi OpenCV (Mode Dry-Run tanpa ESP32)
```powershell
python vision_pipeline.py --dry-run
```

### 3. Build Firmware ESP32 (PlatformIO)
```powershell
cd firmware
pio run
```

### 4. UI Kontrol HP
Buka [mobile_ui/index.html](mobile_ui/index.html) di browser (atau sajikan via ESP32 / local server) lalu masukkan IP ESP32 untuk uji protokol.

---

## Rencana Kerja (5 Pekan)

| Pekan | Fokus Utama | Status |
| :---: | :--- | :--- |
| **1** | Pipeline visi, simulasi plant & PID, skeleton firmware, protokol & UI HP | Sedang berjalan |
| **2** | Tes ULN2003, kalibrasi step per derajat, pasang pulley & belt | Belum mulai |
| **3** | AS5600 (unwrap & ground truth), tuning PID di alat nyata | Belum mulai |
| **4** | Integrasi penuh OpenCV ke ESP32, kontrol HP | Belum mulai |
| **5** | Uji lapangan, perbaikan, laporan akhir | Belum mulai |
