#pragma once

#include <Arduino.h>

class AS5600Sensor {
public:
    void begin();

    // Membaca sudut poros motor kontinu (sudah di-unwrap, bisa > 360 deg atau negatif).
    // Pada mode stub (Pekan 1-2), mengembalikan sudut estimasi dari open-loop atau 0.0f.
    float readAngle();

    // Mengonversi sudut poros motor (unwrapped) ke estimasi sudut cincin filter ND (deg)
    float readFilterAngleDeg();

    // Reset offset nol (dipanggil setelah homing selesai)
    void resetZero();

    // Status keberadaan sensor fisik (false jika mode stub atau I2C tidak merespons)
    bool isConnected() const;

private:
    float readRawAngleDeg();

    bool initialized_ = false;
    bool connected_ = false;
    float lastRawDeg_ = 0.0f;
    int32_t fullTurns_ = 0;
    float zeroOffsetDeg_ = 0.0f;
};
