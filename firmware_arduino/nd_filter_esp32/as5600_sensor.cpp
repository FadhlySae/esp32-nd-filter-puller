#include "as5600_sensor.h"
#include "config.h"
#include <Wire.h>

namespace {
constexpr uint8_t AS5600_REG_RAW_ANGLE_H = 0x0C;
}  // namespace

void AS5600Sensor::begin() {
#if USE_AS5600_STUB
    connected_ = false;
    initialized_ = true;
    lastRawDeg_ = 0.0f;
    fullTurns_ = 0;
    zeroOffsetDeg_ = 0.0f;
#else
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.beginTransmission(AS5600_I2C_ADDR);
    connected_ = (Wire.endTransmission() == 0);
    if (connected_) {
        lastRawDeg_ = readRawAngleDeg();
        fullTurns_ = 0;
        zeroOffsetDeg_ = lastRawDeg_;
        initialized_ = true;
    }
#endif
}

float AS5600Sensor::readRawAngleDeg() {
#if USE_AS5600_STUB
    return 0.0f;
#else
    Wire.beginTransmission(AS5600_I2C_ADDR);
    Wire.write(AS5600_REG_RAW_ANGLE_H);
    if (Wire.endTransmission(false) != 0) {
        connected_ = false;
        return lastRawDeg_;
    }

    uint8_t received = Wire.requestFrom(AS5600_I2C_ADDR, static_cast<uint8_t>(2));
    if (received < 2) {
        connected_ = false;
        return lastRawDeg_;
    }

    uint16_t highByte = Wire.read();
    uint16_t lowByte = Wire.read();
    uint16_t raw12 = ((highByte & 0x0F) << 8) | lowByte;  // 0..4095
    connected_ = true;
    return (static_cast<float>(raw12) * 360.0f) / 4096.0f;
#endif
}

float AS5600Sensor::readAngle() {
#if USE_AS5600_STUB
    // Stub Pekan 1-2: sensor fisik belum terpasang
    return 0.0f;
#else
    if (!initialized_) {
        return 0.0f;
    }
    float rawDeg = readRawAngleDeg();
    float delta = rawDeg - lastRawDeg_;

    // Multi-turn unwrapping: poros berputar > 360 deg (~540 deg untuk 90 deg cincin ND)
    if (delta > 180.0f) {
        fullTurns_--;
    } else if (delta < -180.0f) {
        fullTurns_++;
    }

    lastRawDeg_ = rawDeg;
    float unwrappedDeg = (static_cast<float>(fullTurns_) * 360.0f) + rawDeg;
    return unwrappedDeg - zeroOffsetDeg_;
#endif
}

float AS5600Sensor::readFilterAngleDeg() {
    return readAngle() / GEAR_RATIO;
}

void AS5600Sensor::resetZero() {
#if !USE_AS5600_STUB
    if (connected_) {
        lastRawDeg_ = readRawAngleDeg();
        fullTurns_ = 0;
        zeroOffsetDeg_ = lastRawDeg_;
    }
#endif
}

bool AS5600Sensor::isConnected() const {
    return connected_;
}
