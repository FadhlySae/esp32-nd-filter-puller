# Protokol Komunikasi (OpenCV <-> ESP32 <-> UI HP)

Komunikasi menggunakan **HTTP REST + JSON** di atas WiFi (port `80`, CORS diaktifkan agar `mobile_ui/index.html` dapat mengakses langsung dari browser HP atau laptop).

Default IP pada mode WiFi AP ESP32: `http://192.168.4.1`

---

## Daftar Endpoint

### 1. `GET /api/status`
Mengambil status real-time kontroler, posisi stepper, dan telemetri sensor.

**Response (`200 OK`):**
```json
{
  "mode": "MANUAL",
  "current_angle_deg": 42.5,
  "target_angle_deg": 45.0,
  "current_steps": 2901,
  "as5600_motor_deg": 255.1,
  "as5600_connected": false,
  "is_moving": true,
  "is_homing": false,
  "target_luminance": 128.0,
  "measured_luminance": 131.4,
  "uptime_ms": 18240
}
```

---

### 2. `POST /api/target`
Mengirim target sudut cincin ND (dari OpenCV PID maupun slider manual HP).

**Request Body:**
```json
{
  "angle_deg": 45.0,
  "target_luminance": 128.0,
  "measured_luminance": 134.2
}
```
- `angle_deg` (`float`, opsional): Sudut target cincin filter ND (`0.0`–`90.0` derajat).
- `target_luminance` & `measured_luminance` (`float`, opsional): Telemetri dari host OpenCV agar dapat dipantau di UI HP.

**Response (`200 OK`):**
```json
{ "ok": true }
```

---

### 3. `POST /api/mode`
Mengubah mode operasi antara `AUTO` (closed-loop PID dari OpenCV) dan `MANUAL` (slider sudut langsung dari HP).

**Request Body:**
```json
{ "mode": "AUTO" }
```

---

### 4. `POST /api/home`
Memulai prosedur *homing* kecepatan rendah menuju stop mekanis `0°` (ND2), lalu me-reset `current_steps = 0` dan offset nol AS5600.

**Response (`200 OK`):**
```json
{ "ok": true, "status": "homing_started" }
```

---

### 5. `POST /api/stop`
Menghentikan gerakan stepper seketika (*emergency stop*) dan memutus arus koil ULN2003.

**Response (`200 OK`):**
```json
{ "ok": true, "status": "stopped" }
```

---

## Catatan Latensi & Frekuensi
- Laju pengiriman dari `vision_pipeline.py` dibatasi ke **5–10 Hz** (`100–200 ms` per request) untuk menjaga kestabilan WiFi ESP32 dan menghindari antrean request menumpuk.
- Polling UI HP disarankan setiap `300–500 ms` pada `/api/status`.
