#include "stepper_ctrl.h"
#include "config.h"

namespace {
#if STEPPER_FULL_STEP_HIGH_TORQUE
// Urutan 4-fase full-step (2 koil selalu ON -> torsi maksimum untuk 28BYJ-48)
constexpr uint8_t STEP_SEQ_LEN = 4;
constexpr uint8_t STEP_SEQ[4][4] = {
    {1, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 1},
    {1, 0, 0, 1}
};
#else
// Urutan 8-fase half-step untuk 28BYJ-48 melalui ULN2003
constexpr uint8_t STEP_SEQ_LEN = 8;
constexpr uint8_t STEP_SEQ[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1}
};
#endif

float clampAngle(float deg) {
    if (deg < ND_MIN_DEG) return ND_MIN_DEG;
    if (deg > ND_MAX_DEG) return ND_MAX_DEG;
    return deg;
}
}  // namespace

void StepperCtrl::begin() {
    pinMode(PIN_ULN_IN1, OUTPUT);
    pinMode(PIN_ULN_IN2, OUTPUT);
    pinMode(PIN_ULN_IN3, OUTPUT);
    pinMode(PIN_ULN_IN4, OUTPUT);
    releaseCoils();
    lastStepMicros_ = micros();
    lastMoveMillis_ = millis();
}

void StepperCtrl::setTargetAngleDeg(float angleDeg) {
    if (homing_) {
        return;  // Abaikan perintah target biasa selama proses homing
    }
    float clamped = clampAngle(angleDeg);
    targetSteps_ = static_cast<int32_t>(lroundf(clamped * STEPS_PER_FILTER_DEG));
}

void StepperCtrl::startHoming() {
    homing_ = true;
    homingRemainingSteps_ =
        static_cast<int32_t>(lroundf(HOMING_OVERTRAVEL_DEG * STEPS_PER_FILTER_DEG));
    lastStepMicros_ = micros();
}

void StepperCtrl::emergencyStop() {
    homing_ = false;
    homingRemainingSteps_ = 0;
    targetSteps_ = currentSteps_;
    releaseCoils();
}

void StepperCtrl::update() {
    uint32_t nowUs = micros();

    if (homing_) {
        if (nowUs - lastStepMicros_ >= HOMING_STEP_INTERVAL_US) {
            lastStepMicros_ = nowUs;
            if (homingRemainingSteps_ > 0) {
                // Putar mundur lambat menuju stop mekanis (ND2 / 0 deg)
                stepOnce(-1 * MOTOR_DIR_SIGN);
                homingRemainingSteps_--;
                lastMoveMillis_ = millis();
            } else {
                // Homing selesai: tetapkan posisi saat ini sebagai 0 deg
                homing_ = false;
                currentSteps_ = 0;
                targetSteps_ = 0;
                releaseCoils();
            }
        }
        return;
    }

    if (currentSteps_ != targetSteps_) {
        if (nowUs - lastStepMicros_ >= STEP_INTERVAL_US) {
            lastStepMicros_ = nowUs;
            int8_t logicalDir = (targetSteps_ > currentSteps_) ? 1 : -1;
            stepOnce(logicalDir * MOTOR_DIR_SIGN);
            currentSteps_ += logicalDir;
            lastMoveMillis_ = millis();
        }
    } else if (coilsEnergized_ && (millis() - lastMoveMillis_ >= COIL_IDLE_TIMEOUT_MS)) {
        releaseCoils();
    }
}

void StepperCtrl::stepOnce(int8_t dir) {
    if (dir >= 0) {
        stepPhase_ = (stepPhase_ + 1) % STEP_SEQ_LEN;
    } else {
        stepPhase_ = (stepPhase_ + STEP_SEQ_LEN - 1) % STEP_SEQ_LEN;
    }
    writeHalfStepPhase(stepPhase_);
    coilsEnergized_ = true;
}

void StepperCtrl::writeHalfStepPhase(uint8_t phase) {
    digitalWrite(PIN_ULN_IN1, STEP_SEQ[phase][0]);
    digitalWrite(PIN_ULN_IN2, STEP_SEQ[phase][1]);
    digitalWrite(PIN_ULN_IN3, STEP_SEQ[phase][2]);
    digitalWrite(PIN_ULN_IN4, STEP_SEQ[phase][3]);
}

void StepperCtrl::releaseCoils() {
    digitalWrite(PIN_ULN_IN1, LOW);
    digitalWrite(PIN_ULN_IN2, LOW);
    digitalWrite(PIN_ULN_IN3, LOW);
    digitalWrite(PIN_ULN_IN4, LOW);
    coilsEnergized_ = false;
}

float StepperCtrl::getCurrentAngleDeg() const {
    return static_cast<float>(currentSteps_) / STEPS_PER_FILTER_DEG;
}

float StepperCtrl::getTargetAngleDeg() const {
    return static_cast<float>(targetSteps_) / STEPS_PER_FILTER_DEG;
}

int32_t StepperCtrl::getCurrentSteps() const {
    return currentSteps_;
}

bool StepperCtrl::isMoving() const {
    return homing_ || (currentSteps_ != targetSteps_);
}

bool StepperCtrl::isHoming() const {
    return homing_;
}
