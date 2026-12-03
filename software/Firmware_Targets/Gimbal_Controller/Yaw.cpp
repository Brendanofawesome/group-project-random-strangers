#include "config.h"

#if GIMBAL_AXIS == GIMBAL_AXIS_YAW
#include <Arduino.h>
#include <SimpleFOC.h>
#include <cmath>

#include "I2C_Driver.h"
#include "analog_hall_sensor.h"
#include "axis_control.h"
#include "homing.h"
#include "motor_control.h"

#ifdef doAutoTune
#include "autotune.h"
#endif

namespace {
analog_hall_sensor sensor;
Commander commander('\n', false);
float zeroOffset = YAW_STATIC_OFFSET;
float relativeTarget = NAN;
float pendingHostTarget = NAN;

bool isAngleMode() {
    const auto mode = getMotor()->controller;
    return mode == MotionControlType::angle || mode == MotionControlType::angle_nocascade;
}

void setRelativeTarget(float angle) {
    relativeTarget = fminf(fmaxf(angle, 0.0f), _2PI);
    setMotorTargetAngle(zeroOffset + relativeTarget);
    setI2CTargetAngle(relativeTarget);
    if (DEBUG) Serial.printf("Yaw target %.4f rad (shaft %.4f rad)\n",
                             relativeTarget, getMotorTargetAngle());
}
}

bool initializeYaw() {
    sensor.init();
    if (!initializeMotorControl(&sensor, DEBUG ? &commander : nullptr)) {
        if (DEBUG) Serial.println("Yaw motor control initialization failed");
        return false;
    }

    auto* motor = getMotor();
    initializeHomingSensor();
    if (!home(motor) || !isHomed()) {
        motor->disable();
        if (DEBUG) Serial.println("Yaw homing failed");
        return false;
    }
    zeroOffset = YAW_STATIC_OFFSET + getHomeOffset();

#ifdef doAutoTune
    if (!DEBUG) Serial.begin(115200);
    Serial.println("Starting yaw autotune");
    runTune(motor);
#endif

    motor->loopFOC();
    const float currentAngle = motor->shaftAngle();
    if (!std::isfinite(currentAngle) || !std::isfinite(zeroOffset)) {
        motor->disable();
        if (DEBUG) Serial.println("Invalid yaw angle or offset");
        return false;
    }

    const float wholeTurns = floorf((currentAngle - zeroOffset) / _2PI);
    zeroOffset += wholeTurns * _2PI;
    setMotorTargetAngle(currentAngle);
    relativeTarget = fminf(fmaxf(currentAngle - zeroOffset, 0.0f), _2PI);
    setI2CTargetAngle(relativeTarget);
    setI2CCurrentAngle(currentAngle - zeroOffset);

    if (DEBUG) Serial.printf("Yaw home offset %.4f rad, shifted by %.0f turns to %.4f rad\n",
                             getHomeOffset(), wholeTurns, zeroOffset);
    return true;
}

void updateYaw(float newTargetAngle) {
    if (std::isfinite(newTargetAngle)) pendingHostTarget = newTargetAngle;

    if (DEBUG) {
        const auto previousMode = getMotor()->controller;
        const float previousTarget = getMotorTargetAngle();
        commander.run(Serial);
        if (isAngleMode()) {
            const float serialTarget = getMotorTargetAngle();
            if (serialTarget != previousTarget && std::isfinite(serialTarget)) {
                setRelativeTarget(serialTarget);
            } else if (getMotor()->controller != previousMode || !std::isfinite(serialTarget)) {
                setRelativeTarget(relativeTarget);
            }
        }
    }

    if (isAngleMode() && std::isfinite(pendingHostTarget)) {
        setRelativeTarget(pendingHostTarget);
        pendingHostTarget = NAN;
    }

    updateMotorControl();
    setI2CCurrentAngle(getMotorCurrentAngle() - zeroOffset);
}
#endif
