#include <Arduino.h>
#include <SimpleFOC.h>
#include <math.h>

#include "config.h"
#include "I2C_Driver.h"
#include "motor_control.h"
#include "homing.h"

#ifdef doAutoTune
    #include "autotune.h"
#endif

#include "analog_hall_sensor.h"
#include "MT6816.h"


static float zeroShaftAngle = IS_PITCH ? PITCH_STATIC_OFFSET : YAW_STATIC_OFFSET;

static analog_hall_sensor analog_sensor;
static MT6816_custom magnetic_encoder(HALL_SENSOR_CS_PIN, 500000); // 500 kHz
static Sensor* selected_sensor = IS_PITCH ? static_cast<Sensor*>(&magnetic_encoder) : static_cast<Sensor*>(&analog_sensor);


Commander commander('\n', false);

static bool isPositionControl() {
    const auto controller = getMotor()->controller;
    return controller == MotionControlType::angle || controller == MotionControlType::angle_nocascade;
}

static float nearestEquivalentAngle(float angle, float reference) {
    const float turns = roundf((reference - angle) / _2PI);
    return angle + turns * _2PI;
}

static bool setRelativeTargetAngle(float relativeAngle, float currentAngle) {
    if (!isfinite(relativeAngle)) return false;

    float target = zeroShaftAngle + relativeAngle;
    if (IS_YAW) {
        // Pick the equivalent target nearest the current multi-turn shaft angle.
        target = nearestEquivalentAngle(target, currentAngle);
    }

    if (!isfinite(target)) return false;
    setMotorTargetAngle(target);
    return true;
}

void setup() {
    if (DEBUG) {
        Serial.begin(115200);
        if (TARGET == Axis::Pitch) {
            Serial.println("Starting Gimbal ESP32 (PITCH)...");
        } else if (TARGET == Axis::Yaw) {
            Serial.println("Starting Gimbal ESP32 (YAW)...");
        } else {
            Serial.println("Starting Gimbal ESP32 (UNKNOWN TARGET)...");
        }

        SimpleFOCDebug::enable(&Serial);
        delay(500);

        #if defined(CONFIG_IDF_TARGET_ESP32C3)
        commander.add('I', printDebug, "Print I2C Debug");
        #endif
    }

    if (!initialize_i2c()) {
        if (DEBUG) Serial.println("I2C initialization failed!");
        getMotor()->disable();
        while (true) {
            delay(1000);
        }
    }
    if (DEBUG) Serial.println("I2C initialized successfully!");

    if (IS_YAW) {
        analog_sensor.init();
    } else if (IS_PITCH) {
        SPI.begin(HALL_SENSOR_CLK_PIN, HALL_SENSOR_MISO_PIN, HALL_SENSOR_MOSI_PIN, HALL_SENSOR_CS_PIN);
        gpio_set_drive_capability(static_cast<gpio_num_t>(HALL_SENSOR_CLK_PIN), GPIO_DRIVE_CAP_0);
        gpio_set_drive_capability(static_cast<gpio_num_t>(HALL_SENSOR_MOSI_PIN), GPIO_DRIVE_CAP_0);
        magnetic_encoder.init(&SPI);
        gpio_set_drive_capability(static_cast<gpio_num_t>(HALL_SENSOR_CLK_PIN), GPIO_DRIVE_CAP_0);
        gpio_set_drive_capability(static_cast<gpio_num_t>(HALL_SENSOR_MOSI_PIN), GPIO_DRIVE_CAP_0);
    } else {
        if (DEBUG) Serial.println("Axis not selected!");
        while (true) {
            delay(1000);
        }
    }

    if (!initializeMotorControl(selected_sensor, DEBUG ? &commander : nullptr)) {
        if (DEBUG) Serial.println("Motor control initialization failed!");
        while (true) {
            delay(1000);
        }
    }

    if (IS_YAW) {
        initializeHomingSensor();
        if (!home(getMotor()) || !isHomed()) {
            if (DEBUG) Serial.println("Motor homing failed!");
            getMotor()->disable();
            while (true) {
                delay(1000);
            }
        }

        zeroShaftAngle = YAW_STATIC_OFFSET + getHomeOffset();
        if (DEBUG) Serial.printf("Home Offset: %.4f, Total Offset: %.4f\n", getHomeOffset(), zeroShaftAngle);
    }

    #ifdef doAutoTune
        if (!DEBUG) {
            Serial.begin(115200);
        }
        Serial.println("Starting autotune");
        runTune(getMotor());
    #endif

    getMotor()->loopFOC();
    getMotor()->sensor->update();
    const float currentAngle = getMotor()->shaftAngle();
    if (!isfinite(currentAngle) || !isfinite(zeroShaftAngle)) {
        if (DEBUG) Serial.println("Invalid shaft angle or zero offset!");
        getMotor()->disable();
        while (true) {
            delay(1000);
        }
    }

    if (IS_PITCH) {
        // Align the calibrated pitch zero once, even if startup is just below it.
        zeroShaftAngle = nearestEquivalentAngle(PITCH_STATIC_OFFSET, currentAngle);
    }

    // Hold the startup position and publish offset-relative angles before READY.
    setMotorTargetAngle(currentAngle);
    const float relativeAngle = currentAngle - zeroShaftAngle;
    setI2CTargetAngle(relativeAngle);
    setI2CCurrentAngle(relativeAngle);

    if (DEBUG) {
        Serial.printf("Zero shaft angle: %.4f rad\n", zeroShaftAngle);
        if (IS_PITCH) {
            Serial.printf("Absolute pitch target range: %.4f to %.4f rad\n", zeroShaftAngle, zeroShaftAngle + _2PI);
        }
        Serial.printf("Current Position: %.4f, Target: %.4f\n", currentAngle, getMotor()->target);
    }

    setReady(true);
}

void loop() {
    if (DEBUG) {
        const float previousTarget = getMotorTargetAngle();
        commander.run(Serial);
        const float requestedAngle = getMotorTargetAngle();
        if (requestedAngle != previousTarget && isPositionControl()) {
            const float relativeTarget = normalizeI2CTargetAngle(requestedAngle);
            const float currentAngle = IS_YAW ? getMotor()->shaftAngle() : 0.0f;
            if (setRelativeTargetAngle(relativeTarget, currentAngle)) {
                setI2CTargetAngle(relativeTarget);
                Serial.printf("New target angle: %.4f radians\n", getMotorTargetAngle());
            } else {
                setMotorTargetAngle(previousTarget);
            }
        }
    }

    if (isPositionControl()) {
        const float currentAngle = IS_YAW ? getMotor()->shaftAngle() : 0.0f;
        float relativeTarget;
        if (isfinite(currentAngle) && takeI2CTargetAngle(relativeTarget)) {
            if (setRelativeTargetAngle(relativeTarget, currentAngle) && DEBUG) {
                Serial.printf("New target angle: %.4f radians, offset to %.4f radians\n",
                              relativeTarget, getMotorTargetAngle());
            }
        }
    }

    updateMotorControl();
    setI2CCurrentAngle(getMotorCurrentAngle() - zeroShaftAngle);
}
