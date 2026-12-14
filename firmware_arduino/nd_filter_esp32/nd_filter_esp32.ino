#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "as5600_sensor.h"
#include "comms.h"
#include "config.h"
#include "stepper_ctrl.h"

namespace {
SystemState gState;
SemaphoreHandle_t gStateMutex = nullptr;

StepperCtrl gStepper;
AS5600Sensor gSensor;

void commsTask(void* /*pvParameters*/) {
    Serial.printf("[CORE %d] commsTask dimulai\n", xPortGetCoreID());
    commsInit(&gState, gStateMutex);

    for (;;) {
        commsLoop();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void controlTask(void* /*pvParameters*/) {
    Serial.printf("[CORE %d] controlTask dimulai\n", xPortGetCoreID());
    gStepper.begin();
    gSensor.begin();

    bool prevHoming = false;
    uint32_t lastTelemetryMs = 0;

    for (;;) {
        // 1. Ambil perintah terbaru dari Core 0
        if (xSemaphoreTake(gStateMutex, 0) == pdTRUE) {
            if (gState.requestStop) {
                gStepper.emergencyStop();
                gState.requestStop = false;
                gState.requestHome = false;
                gState.hasNewAngleCmd = false;
            } else if (gState.requestHome) {
                gStepper.startHoming();
                gState.requestHome = false;
                gState.hasNewAngleCmd = false;
            } else if (gState.hasNewAngleCmd) {
                float reqDeg = gState.requestedAngleDeg;
                gStepper.setTargetAngleDeg(reqDeg);
                Serial.printf("[CTRL] Target: %.1f deg | Steps: %ld -> %ld\n",
                              reqDeg,
                              static_cast<long>(gStepper.getCurrentSteps()),
                              static_cast<long>(lroundf(reqDeg * STEPS_PER_FILTER_DEG)));
                gState.hasNewAngleCmd = false;
            }
            xSemaphoreGive(gStateMutex);
        }

        // 2. Jalankan step motor secara non-blocking
        gStepper.update();

        // Reset zero AS5600 tepat saat homing selesai
        bool nowHoming = gStepper.isHoming();
        if (prevHoming && !nowHoming) {
            gSensor.resetZero();
        }
        prevHoming = nowHoming;

        // 3. Perbarui telemetri untuk Core 0 tiap ~50 ms (20 Hz)
        uint32_t nowMs = millis();
        if (nowMs - lastTelemetryMs >= 50) {
            lastTelemetryMs = nowMs;
            float motorDeg = gSensor.readAngle();

            if (xSemaphoreTake(gStateMutex, 0) == pdTRUE) {
                gState.currentAngleDeg = gStepper.getCurrentAngleDeg();
                gState.targetAngleDeg = gStepper.getTargetAngleDeg();
                gState.currentSteps = gStepper.getCurrentSteps();
                gState.as5600MotorDeg = motorDeg;
                gState.as5600Connected = gSensor.isConnected();
                gState.isMoving = gStepper.isMoving();
                gState.isHoming = nowHoming;
                xSemaphoreGive(gStateMutex);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
}  // namespace

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== ND Filter Closed-Loop PID Controller (ESP32) ===");

    gStateMutex = xSemaphoreCreateMutex();
    if (gStateMutex == nullptr) {
        Serial.println("[FATAL] Gagal membuat mutex FreeRTOS!");
        while (true) {
            delay(1000);
        }
    }

    xTaskCreatePinnedToCore(
        commsTask,
        "CommsTask",
        4096,
        nullptr,
        1,
        nullptr,
        CORE_COMMS
    );

    xTaskCreatePinnedToCore(
        controlTask,
        "ControlTask",
        4096,
        nullptr,
        2,
        nullptr,
        CORE_CONTROL
    );
}

void loop() {
    // Tidak digunakan: semua logika berjalan di FreeRTOS tasks Core 0 dan Core 1
    vTaskDelay(pdMS_TO_TICKS(1000));
}
