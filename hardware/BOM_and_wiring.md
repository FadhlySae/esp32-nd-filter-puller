# Bill of Materials (BOM) & Wiring Hardware

## 1. Daftar Komponen (BOM)

| No | Komponen | Spesifikasi | Qty | Fungsi |
| :-: | :--- | :--- | :-: | :--- |
| 1 | Filter Optik | K&F Concept 2in1 CPL + ND2–ND32 C Series 72mm | 1 | Plant optik (fokus rotasi cincin ND) |
| 2 | Stepper Motor | 28BYJ-48 5V (half-step: 4096 step/rev) | 1 | Aktuator pemutar belt |
| 3 | Driver Motor | ULN2003 module | 1 | Driver 4-fase stepper |
| 4 | Pulley | GT2 20T, bore 5mm | 1 | Terpasang di poros 28BYJ-48 |
| 5 | Timing Belt | GT2 lebar 6mm (konsep *focus puller*) | 1 | Transmisi pulley ke cincin ND |
| 6 | Fastener | Baut & mur M3 + bracket mounting | Secukupnya | Dudukan motor & tensioner |
| 7 | Mikrokontroler | ESP32 Dev Module | 1 | Kontroler dual-core + WiFi |
| 8 | Sensor Sudut | AS5600 (I2C 12-bit) + magnet neodymium **diametral** | 1 | Opsional (*ground truth* laporan) |
| 9 | Catu Daya | Buck converter LM2596 (set 5.0V) | 1 | Suplai daya terpisah untuk stepper |

---

## 2. Pinout ESP32 Dev Module

### A. Driver ULN2003 (Stepper 28BYJ-48)
| Pin ULN2003 | Pin ESP32 | Keterangan |
| :--- | :--- | :--- |
| `IN1` | `GPIO 19` | Fase A |
| `IN2` | `GPIO 18` | Fase B |
| `IN3` | `GPIO 5` | Fase C |
| `IN4` | `GPIO 17` | Fase D |
| `5V` (VCC) | **LM2596 Out +5V** | **JANGAN** ambil dari pin 5V/3V3 ESP32 |
| `GND` | **LM2596 Out GND + ESP32 GND** | Wajib *common ground* |

### B. Sensor AS5600 (I2C, Opsional Pekan 3)
| Pin AS5600 | Pin ESP32 | Keterangan |
| :--- | :--- | :--- |
| `VCC` | `3V3` | 3.3V stabil dari ESP32 |
| `GND` | `GND` | Common ground |
| `SDA` | `GPIO 21` | I2C Data |
| `SCL` | `GPIO 22` | I2C Clock |
| `DIR` | `GND` | Arah default |

---

## 3. Catatan Kalibrasi Rasio Mekanis (Pekan 2)

- Diameter pitch pulley GT2 20T:
  $$D_{\text{pulley}} = \frac{20 \times 2\,\text{mm}}{\pi} \approx 12.73\,\text{mm}$$
- Estimasi diameter luar cincin filter 72mm + ketebalan belt: $D_{\text{filter}} \approx 76\text{–}78\,\text{mm}$.
- Estimasi rasio transmisi:
  $$R = \frac{D_{\text{filter}}}{D_{\text{pulley}}} \approx 6.0$$
- Sehingga untuk memutar cincin ND sebesar `90°`, poros motor berputar sekitar **1.5 putaran** (`540°` ≈ `6144` half-step).
- **Wajib ukur langsung di Pekan 2** lalu perbarui `GEAR_RATIO` dan `STEPS_PER_FILTER_DEG` di `firmware/include/config.h`.
