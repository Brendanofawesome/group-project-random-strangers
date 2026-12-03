#include "config.h"

#if GIMBAL_AXIS == GIMBAL_AXIS_PITCH && GIMBAL_PITCH_MODE == GIMBAL_PITCH_STEPPER
#include <AccelStepper.h>
#include <Arduino.h>
#include <common/pid.h>
#include <cstdio>

#include "I2C_Driver.h"
#include "axis_control.h"
#include "pitch_feedback.h"

namespace {
constexpr uint32_t pidIntervalUs = 1000;
constexpr uint32_t debugIntervalMs = 500;
constexpr float encoderResolution = _2PI / 16384.0f;

MT6816_custom encoder(HALL_SENSOR_CS_PIN, 500000);
AccelStepper stepper(AccelStepper::DRIVER, pitch_step_pin, pitch_dir_pin, 0, 0, false);
PIDController positionPid(pitch_stepper_pid_p, pitch_stepper_pid_i, pitch_stepper_pid_d,
                          pitch_stepper_output_ramp, pitch_stepper_max_velocity);

float stepsPerRadian = 0.0f;
float radiansPerStep = 0.0f;
float deadband = 0.0f;
float targetAngle = 0.0f;
float velocity = 0.0f;
uint32_t lastPidUs = 0;
uint32_t directionChangedUs = 0;
bool directionHigh = false;
bool encoderFault = false;
bool limitFault = false;

void stopStepper() {
    stepper.setSpeed(0.0f);
    velocity = 0.0f;
    positionPid.reset();
}

void reportStepper(float angle, const char* status) {
    if (!DEBUG) return;
    static uint32_t lastReport = 0;
    const uint32_t now = millis();
    if (now - lastReport < debugIntervalMs) return;
    lastReport = now;

    char line[80];
    const int length = std::snprintf(line, sizeof(line),
                                     "Pitch %.4f rad target %.4f speed %.0f %s\n",
                                     angle, targetAngle, stepper.speed(), status);
    // Skip a report if USB TX is busy so it does not delay step pulses.
    if (length > 0 && length < static_cast<int>(sizeof(line)) &&
        Serial.availableForWrite() >= length) {
        Serial.write(reinterpret_cast<const uint8_t*>(line), length);
    }
}
}

bool initializePitchStepper() {
    stepper.setPinsInverted(false, false);
    stepper.enableOutputs();
    digitalWrite(pitch_step_pin, LOW);
    digitalWrite(pitch_dir_pin, LOW);

    if (!pitchTravelConfigured()) {
        if (DEBUG) Serial.println("Configure pitch travel limits before enabling pitch");
        return false;
    }
    if (!std::isfinite(pitch_stepper_steps_per_revolution) ||
        pitch_stepper_steps_per_revolution <= 0.0f ||
        (pitch_stepper_encoder_sign != 1 && pitch_stepper_encoder_sign != -1) ||
        (pitch_stepper_dir_sign != 1 && pitch_stepper_dir_sign != -1) ||
        !std::isfinite(pitch_stepper_max_pulse_rate) || pitch_stepper_max_pulse_rate <= 0.0f ||
        !std::isfinite(pitch_stepper_max_velocity) || pitch_stepper_max_velocity <= 0.0f ||
        pitch_step_pulse_us == 0) {
        if (DEBUG) Serial.println("Configure pitch stepper scale, direction, and speed");
        return false;
    }

    stepsPerRadian = pitch_stepper_steps_per_revolution / _2PI;
    radiansPerStep = 1.0f / stepsPerRadian;
    if (!std::isfinite(radiansPerStep) || radiansPerStep >= pitch_max_angle - pitch_min_angle) {
        if (DEBUG) Serial.println("Pitch step size must fit within the configured travel");
        return false;
    }
    deadband = fmaxf(pitch_stepper_position_deadband, radiansPerStep + encoderResolution);
    stepper.setMinPulseWidth(pitch_step_pulse_us);
    stepper.setMaxSpeed(pitch_stepper_max_pulse_rate);
    positionPid.limit = fminf(pitch_stepper_max_velocity,
                             pitch_stepper_max_pulse_rate / stepsPerRadian);

    initializePitchEncoder(encoder);
    const float angle = pitchAngle(encoder, pitch_stepper_encoder_sign);
    if (!pitchWithinTravel(angle)) {
        if (DEBUG) Serial.println("Pitch encoder invalid or outside travel at startup");
        return false;
    }

    targetAngle = angle;
    setI2CTargetAngle(angle);
    setI2CCurrentAngle(angle);
    positionPid(0.0f);
    lastPidUs = micros();
    directionChangedUs = lastPidUs;
    if (DEBUG) Serial.println("Pitch stepper ready. Telemetry speed is in steps/s.");
    return true;
}

void updatePitchStepper(float newTargetAngle) {
    if (limitFault) return;
    if (std::isfinite(newTargetAngle)) {
        targetAngle = clampPitchTarget(newTargetAngle);
        setI2CTargetAngle(targetAngle);
    }

    encoder.update();
    const float angle = pitchAngle(encoder, pitch_stepper_encoder_sign);
    if (!std::isfinite(angle)) {
        stopStepper();
        if (!encoderFault) setReady(false);
        encoderFault = true;
        reportStepper(angle, "encoder");
        return;
    }

    setI2CCurrentAngle(angle);
    if (!pitchWithinTravel(angle)) {
        stopStepper();
        limitFault = true;
        setReady(false);
        if (DEBUG) Serial.printf("Pitch stepper stopped at travel limit (%.4f rad)\n", angle);
        return;
    }
    if (encoderFault) {
        encoderFault = false;
        positionPid(0.0f);
        lastPidUs = micros();
        setReady(true);
    }

    const float error = targetAngle - angle;
    const uint32_t now = micros();
    const bool atTarget = fabsf(error) <= deadband;
    if (atTarget) stopStepper();
    if (now - lastPidUs >= pidIntervalUs) {
        lastPidUs = now;
        velocity = positionPid(atTarget ? 0.0f : error);
        if (!std::isfinite(velocity)) stopStepper();
    }

    // Check the latest absolute angle before allowing each possible pulse.
    const float clearance = velocity > 0.0f ? pitch_max_angle - angle : angle - pitch_min_angle;
    if (clearance <= radiansPerStep + encoderResolution) stopStepper();
    if (velocity != 0.0f) {
        const float pulseRate = pitch_stepper_dir_sign * velocity * stepsPerRadian;
        const bool nextDirectionHigh = pulseRate > 0.0f;
        if (directionHigh != nextDirectionHigh) {
            directionHigh = nextDirectionHigh;
            digitalWrite(pitch_dir_pin, directionHigh ? HIGH : LOW);
            directionChangedUs = micros();
        }
        if (static_cast<uint32_t>(micros() - directionChangedUs) >= pitch_stepper_dir_setup_us) {
            stepper.setSpeed(pulseRate);
            stepper.runSpeed();
        }
    }
    reportStepper(angle, "ready");
}
#endif
