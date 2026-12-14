#pragma once

#include <Arduino.h>

class StepperCtrl {
public:
    void begin();

    // Memerintahkan target sudut cincin ND dalam derajat [ND_MIN_DEG, ND_MAX_DEG]
    void setTargetAngleDeg(float angleDeg);

    // Memulai prosedur homing lambat menuju stop mekanis (ND2 / 0 deg)
    void startHoming();

    // Menghentikan gerakan segera dan melepaskan koil
    void emergencyStop();

    // Dipanggil secara berkala di Core 1 (non-blocking)
    void update();

    // Mematikan arus semua koil ULN2003 agar motor tidak panas
    void releaseCoils();

    float getCurrentAngleDeg() const;
    float getTargetAngleDeg() const;
    int32_t getCurrentSteps() const;
    bool isMoving() const;
    bool isHoming() const;

private:
    void stepOnce(int8_t dir);
    void writeHalfStepPhase(uint8_t phase);

    int32_t currentSteps_ = 0;
    int32_t targetSteps_ = 0;
    uint8_t stepPhase_ = 0;

    bool homing_ = false;
    int32_t homingRemainingSteps_ = 0;

    uint32_t lastStepMicros_ = 0;
    uint32_t lastMoveMillis_ = 0;
    bool coilsEnergized_ = false;
};
