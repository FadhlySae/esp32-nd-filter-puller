#pragma once

#include <Arduino.h>

// ============================================================================
// 1. Konfigurasi WiFi (Override pribadi lewat secrets.h yang di-gitignore)
// ============================================================================
#if __has_include("secrets.h")
  #include "secrets.h"
#endif

#ifndef WIFI_AP_MODE
  #define WIFI_AP_MODE        1          // 1 = ESP32 buat AP sendiri, 0 = Connect ke router/hotspot
#endif
#ifndef WIFI_SSID
  #define WIFI_SSID           "ND_Filter_ESP32"
#endif
#ifndef WIFI_PASSWORD
  #define WIFI_PASSWORD       "sismik1234"
#endif
#define HTTP_SERVER_PORT      80

// ============================================================================
// 2. Pinout Hardware ESP32 Dev Module
// ============================================================================
// Driver ULN2003 (Stepper 28BYJ-48 5V, suplai dari LM2596 5V + Common GND)
constexpr uint8_t PIN_ULN_IN1 = 19;
constexpr uint8_t PIN_ULN_IN2 = 18;
constexpr uint8_t PIN_ULN_IN3 = 5;
constexpr uint8_t PIN_ULN_IN4 = 17;

// Sensor Posisi AS5600 (I2C 12-bit, opsional / ground truth Pekan 3)
constexpr uint8_t PIN_I2C_SDA = 21;
constexpr uint8_t PIN_I2C_SCL = 22;
constexpr uint8_t AS5600_I2C_ADDR = 0x36;

// Set 1 untuk stub (Pekan 1-2), set 0 saat AS5600 fisik terpasang (Pekan 3)
#define USE_AS5600_STUB       1

// ============================================================================
// 3. Parameter Mekanis & Kalibrasi (WAJIB DIKALIBRASI ULANG DI PEKAN 2!)
// ============================================================================
// 1 = Full-step 2-coil ON (torsi maks +30-40%, 2048 step/rev)
// 0 = Half-step (lebih halus tapi torsi lebih rendah, 4096 step/rev)
#define STEPPER_FULL_STEP_HIGH_TORQUE 1

#if STEPPER_FULL_STEP_HIGH_TORQUE
constexpr int32_t STEPS_PER_MOTOR_REV = 2048;  // 28BYJ-48 full-step (2-phase ON)
#else
constexpr int32_t STEPS_PER_MOTOR_REV = 4096;  // 28BYJ-48 half-step
#endif

constexpr float   GEAR_RATIO          = 12.0f;  // Estimasi: pulley GT2 20T (~12.73mm) ke cincin 72mm (~76mm), default 6.0f
constexpr float   STEPS_PER_FILTER_DEG =
    (static_cast<float>(STEPS_PER_MOTOR_REV) * GEAR_RATIO) / 360.0f;

constexpr float   ND_MIN_DEG = 0.0f;           // Stop mekanis ND2
constexpr float   ND_MAX_DEG = 90.0f;          // Stop mekanis ND32 (estimasi, ukur di Pekan 2)

// Arah putar motor (+1 atau -1) agar sudut meningkat menuju ND lebih gelap
constexpr int8_t  MOTOR_DIR_SIGN = 1;

// ============================================================================
// 4. Parameter Kecepatan & Keamanan Stepper
// ============================================================================
#if STEPPER_FULL_STEP_HIGH_TORQUE
constexpr uint32_t STEP_INTERVAL_US        = 4500;  // ~222 full-step/s (torsi tinggi)
constexpr uint32_t HOMING_STEP_INTERVAL_US = 6500;  // Lambat untuk homing ke stop mekanis
#else
constexpr uint32_t STEP_INTERVAL_US        = 2500;  // ~400 half-step/s
constexpr uint32_t HOMING_STEP_INTERVAL_US = 3800;  // Lambat untuk homing ke stop mekanis
#endif
constexpr float    HOMING_OVERTRAVEL_DEG   = 95.0f; // Sudut mundur maksimum saat homing
constexpr uint32_t COIL_IDLE_TIMEOUT_MS    = 3000;  // Matikan koil setelah idle 3 detik

// ============================================================================
// 5. Konfigurasi FreeRTOS Dual-Core
// ============================================================================
constexpr BaseType_t CORE_COMMS   = 0;  // WiFi + HTTP API + UI HP
constexpr BaseType_t CORE_CONTROL = 1;  // Loop kontrol & stepper
