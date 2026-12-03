#include "config.h"

#if GIMBAL_AXIS == GIMBAL_AXIS_PITCH && GIMBAL_PITCH_MODE == GIMBAL_PITCH_BLDC
#include <cctype>
#include <cstdlib>

#include "I2C_Driver.h"
#include "axis_control.h"
#include "motor_control.h"
#include "pitch_feedback.h"

namespace {
MT6816_custom encoder(HALL_SENSOR_CS_PIN, 500000);
Commander commander('\n', false);

#ifdef pitch_sensor_direction
constexpr Direction sensorDirection = pitch_sensor_direction;
#else
constexpr Direction sensorDirection = Direction::UNKNOWN;
#endif
constexpr int encoderSign = static_cast<int>(sensorDirection);
#ifdef pitch_zero_electrical_angle
constexpr float electricalZero = pitch_zero_electrical_angle;
#else
constexpr float electricalZero = NAN;
#endif

float shaftOffset = 0.0f;
float targetAngle = NAN;
float serialTarget = NAN;
bool faulted = false;

void readSerialTarget(char* command) {
    char* end;
    const float angle = std::strtof(command, &end);
    if (end == command) {
        Serial.printf("Pitch target %.4f rad\n", targetAngle);
        return;
    }
    while (std::isspace(static_cast<unsigned char>(*end))) ++end;
    if (*end == '\0' && std::isfinite(angle)) serialTarget = angle;
}

bool verifyPitchFeedback(float angle) {
    setI2CCurrentAngle(angle);
    // The continuous FOC shaft coordinate must stay on the same turn as at startup.
    if (pitchWithinTravel(angle) &&
        fabsf(getMotor()->shaftAngle() - (shaftOffset + angle)) < 0.01f) {
        return true;
    }
    getMotor()->disable();
    setReady(false);
    faulted = true;
    if (DEBUG) Serial.println("Pitch BLDC stopped: invalid feedback or travel limit");
    return false;
}
}

bool initializePitchBldc() {
    if (!pitchTravelConfigured()) {
        if (DEBUG) Serial.println("Configure pitch travel limits before enabling pitch");
        return false;
    }
    if ((sensorDirection != Direction::CW && sensorDirection != Direction::CCW) ||
        !std::isfinite(electricalZero) || electricalZero < 0.0f || electricalZero >= _2PI) {
        if (DEBUG) Serial.println("Configure the pitch BLDC sensor direction and electrical zero");
        return false;
    }

    initializePitchEncoder(encoder);
    float angle = pitchAngle(encoder, encoderSign);
    if (!pitchWithinTravel(angle)) {
        if (DEBUG) Serial.println("Pitch encoder invalid or outside travel at startup");
        return false;
    }

    auto* motor = getMotor();
    motor->sensor_direction = sensorDirection;
    motor->zero_electric_angle = electricalZero;
    // Keep debug input on the bounded target path. The raw motor command can change modes.
    if (!initializeMotorControl(&encoder, nullptr)) {
        if (DEBUG) Serial.println("Pitch BLDC motor control initialization failed");
        return false;
    }

    motor->loopFOC();
    angle = pitchAngle(encoder, encoderSign);
    const float shaftAngle = motor->shaftAngle();
    if (!pitchWithinTravel(angle) || !std::isfinite(shaftAngle) ||
        motor->sensor_direction != sensorDirection ||
        (motor->controller != MotionControlType::angle &&
         motor->controller != MotionControlType::angle_nocascade)) {
        motor->disable();
        if (DEBUG) Serial.println("Pitch BLDC requires valid feedback and closed-loop angle mode");
        return false;
    }

    shaftOffset = shaftAngle - angle;
    targetAngle = angle;
    setMotorTargetAngle(shaftAngle);
    setI2CTargetAngle(angle);
    setI2CCurrentAngle(angle);
    if (DEBUG) {
        commander.add('T', readSerialTarget, "pitch target (rad)");
        Serial.println("Pitch BLDC ready. Send T<radians> for a target or T to read it.");
    }
    return true;
}

void updatePitchBldc(float newTargetAngle) {
    if (faulted) return;

    if (DEBUG) commander.run(Serial);
    const float requestedAngle = std::isfinite(newTargetAngle) ? newTargetAngle : serialTarget;
    serialTarget = NAN;

    encoder.update();
    if (!verifyPitchFeedback(pitchAngle(encoder, encoderSign))) return;

    if (std::isfinite(requestedAngle)) {
        targetAngle = clampPitchTarget(requestedAngle);
        setMotorTargetAngle(shaftOffset + targetAngle);
        setI2CTargetAngle(targetAngle);
    }

    updateMotorControl();
    // SimpleFOC takes its own sample in loopFOC().
    verifyPitchFeedback(pitchAngle(encoder, encoderSign));
}
#endif
