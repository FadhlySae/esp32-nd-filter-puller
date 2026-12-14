#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

enum class ControlMode : uint8_t {
    MANUAL = 0,
    AUTO_PID = 1
};

struct SystemState {
    ControlMode mode = ControlMode::MANUAL;

    // Perintah dari Core 0 (OpenCV / HP) ke Core 1
    float requestedAngleDeg = 0.0f;
    bool  hasNewAngleCmd = false;
    bool  requestHome = false;
    bool  requestStop = false;

    // Telemetri dari Vision Host (opsional, untuk tampilan di UI HP)
    float targetLuminance = 128.0f;
    float measuredLuminance = 0.0f;

    // Status dari Core 1 (Stepper & Sensor) ke Core 0
    float currentAngleDeg = 0.0f;
    float targetAngleDeg = 0.0f;
    int32_t currentSteps = 0;
    float as5600MotorDeg = 0.0f;
    bool isMoving = false;
    bool isHoming = false;
    bool as5600Connected = false;
};

void commsInit(SystemState* sharedState, SemaphoreHandle_t stateMutex);
void commsLoop();
