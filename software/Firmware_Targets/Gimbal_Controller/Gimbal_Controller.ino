#include <Arduino.h>
#include <SimpleFOC.h>
#include <math.h>

#include "config.h"
#include "I2C_Driver.h"
#include "axis_control.h"

namespace {
#if GIMBAL_AXIS == GIMBAL_AXIS_YAW
constexpr auto initializeAxis = initializeYaw;
constexpr auto updateAxis = updateYaw;
constexpr const char* axisName = "yaw BLDC";
#elif GIMBAL_PITCH_MODE == GIMBAL_PITCH_BLDC
constexpr auto initializeAxis = initializePitchBldc;
constexpr auto updateAxis = updatePitchBldc;
constexpr const char* axisName = "pitch BLDC";
#else
constexpr auto initializeAxis = initializePitchStepper;
constexpr auto updateAxis = updatePitchStepper;
constexpr const char* axisName = "pitch stepper";
#endif

bool initialized = false;
}

void setup() {
    if (DEBUG) {
        Serial.begin(115200);
        SimpleFOCDebug::enable(&Serial);
        Serial.printf("Starting gimbal (%s)\n", axisName);
    }

    if (!initialize_i2c()) {
        if (DEBUG) Serial.println("I2C initialization failed");
        return;
    }

    initialized = initializeAxis();
    setReady(initialized);
}

void loop() {
    if (!initialized) {
        delay(100);
        return;
    }

    float newTargetAngle = NAN;
    takeI2CTargetAngle(newTargetAngle);
    updateAxis(newTargetAngle);
}
