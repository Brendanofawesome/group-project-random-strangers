#include <Arduino.h>
#include <SimpleFOC.h>
#include <SPI.h>
#include <cmath>
#include <driver/gpio.h>

#include "../../Gimbal_Controller/MT6816.h"
#include "../../Gimbal_Controller/MT6816.cpp"

constexpr int kSck = 0;
constexpr int kMiso = 1;
constexpr int kMosi = 3;
constexpr int kCs = 4;
constexpr int kPwmA = 10;
constexpr int kPwmB = 20;
constexpr int kPwmC = 21;
constexpr int kEnable = 7;
constexpr int kPolePairs = 11;
constexpr float kSupplyVolts = 24.0f;
constexpr float kAlignmentVolts = 2.5f;
constexpr uint32_t kSpiHz = 500000;

// Set UNKNOWN to repeat the direction sweep and pole-pair check on every trial.
constexpr Direction kDirection = Direction::UNKNOWN;
constexpr int kTrials = 15;
constexpr float kOutlierDegrees = 15.0f;
constexpr float kMoveAngleDegrees = 39.0f; // Forward mechanical movement after each trial. Set to zero to skip it.
constexpr unsigned long kBetweenTrialsMs = 250;
constexpr float kMoveStepDegrees = 0.75f;
constexpr unsigned long kMoveStepMs = 25;
constexpr float kMoveToleranceDegrees = 3.0f;

constexpr float kTurn = 6.28318530718f;
constexpr float kDegreesPerRad = 360.0f / kTurn;
static_assert(kTrials > 0 && kOutlierDegrees > 0 && kOutlierDegrees < 180,
              "Set a positive trial count and an outlier threshold between 0 and 180 degrees.");
static_assert(kMoveAngleDegrees >= 0.0f && kMoveAngleDegrees / kMoveStepDegrees < INT32_MAX,
              "Set a nonnegative mechanical move angle.");

class TestEncoder : public MT6816_custom {
public:
    using MT6816_custom::MT6816_custom;

    void update() override {
        MT6816_custom::update();
        if (hasError()) ++rejectedUpdates;
    }

    unsigned rejectedUpdates = 0;
};

struct Trial {
    float angle = NAN;
    Direction direction = Direction::UNKNOWN;
};

TestEncoder encoder(kCs, kSpiHz);
BLDCDriver3PWM driver(kPwmA, kPwmB, kPwmC, kEnable);
BLDCMotor motor(kPolePairs);
bool ready = false;

float distanceDegrees(float a, float b) {
    return std::fabs(std::remainder(a - b, kTurn)) * kDegreesPerRad;
}

const char* directionName(Direction dir) {
    return dir == Direction::CW ? "CW" : "CCW";
}

void reportTrials(const Trial* trials, int attempted) {
    int valid = 0;
    int center = -1;
    int bestCount = 0;
    float bestDistance = INFINITY;
    for (int i = 0; i < attempted; ++i) {
        if (!std::isfinite(trials[i].angle)) continue;
        ++valid;
        int count = 0;
        float totalDistance = 0.0f;
        for (int j = 0; j < attempted; ++j) {
            if (trials[j].direction != trials[i].direction) continue;
            const float distance = distanceDegrees(trials[i].angle, trials[j].angle);
            if (!(distance <= kOutlierDegrees)) continue;
            ++count;
            totalDistance += distance;
        }
        if (count > bestCount || (count == bestCount && totalDistance < bestDistance)) {
            center = i;
            bestCount = count;
            bestDistance = totalDistance;
        }
    }

    if (bestCount < 2 || bestCount <= valid / 2) {
        Serial.printf("No repeatable offset. %d/%d valid trials agree within %.1f degrees.\n",
                      bestCount, valid, kOutlierDegrees);
        return;
    }

    float sinSum = 0.0f;
    float cosSum = 0.0f;
    const Trial& reference = trials[center];
    for (int i = 0; i < attempted; ++i) {
        if (!std::isfinite(trials[i].angle)) continue;
        const float distance = distanceDegrees(trials[i].angle, reference.angle);
        if (trials[i].direction != reference.direction) {
            Serial.printf("OUTLIER trial %d changed sensor direction.\n", i + 1);
        } else if (distance > kOutlierDegrees) {
            Serial.printf("OUTLIER trial %d was %.2f electrical degrees from the reference.\n",
                          i + 1, distance);
        } else {
            sinSum += std::sin(trials[i].angle);
            cosSum += std::cos(trials[i].angle);
        }
    }

    float mean = std::atan2(sinSum, cosSum);
    if (mean < 0.0f) mean += kTurn;
    if (mean >= kTurn) mean -= kTurn;
    Serial.printf("Kept %d/%d trials. Outliers %d, failed %d.\n",
                  bestCount, attempted, valid - bestCount, attempted - valid);
    Serial.printf("Circular mean %.10f rad (%.6f electrical degrees), direction %s.\n",
                  mean, mean * kDegreesPerRad, directionName(reference.direction));
}

bool advanceMotor() {
    encoder.update();
    const float startShaft = motor.shaftAngle();
    const float startPhase = motor.electricalAngle();
    if (encoder.hasError() || !std::isfinite(startShaft) || !std::isfinite(startPhase)) return false;

    const int steps = 1 + static_cast<int>(kMoveAngleDegrees / kMoveStepDegrees);
    const float electricalTravel = kMoveAngleDegrees * kPolePairs / kDegreesPerRad;

    // Start the rotating field at the measured rotor phase and hold it at the final position.
    for (int step = 0; step <= steps; ++step) {
        const float phase = _normalizeAngle(startPhase + electricalTravel * (static_cast<float>(step) / steps));
        motor.setPhaseVoltage(0.0f, kAlignmentVolts, phase);
        delay(kMoveStepMs);
        encoder.update();
        if (encoder.hasError()) return false;
    }

    delay(kBetweenTrialsMs);
    encoder.update();
    if (encoder.hasError()) return false;

    const float endShaft = motor.shaftAngle();
    const float movedDegrees = (endShaft - startShaft) * kDegreesPerRad;
    Serial.printf("Move requested %.3f mechanical degrees, measured %+.3f, shaft now %.3f degrees.\n",
                  kMoveAngleDegrees, movedDegrees, endShaft * kDegreesPerRad);
    return movedDegrees > 0.0f && std::fabs(movedDegrees - kMoveAngleDegrees) <= kMoveToleranceDegrees;
}

void runAlignments() {
    Serial.println("Starting Alignment Trials...");
    Trial trials[kTrials];
    int attempted = 0;
    bool holdingPosition = false;
    for (int i = 0; i < kTrials; ++i) {
        ++attempted;
        encoder.rejectedUpdates = 0;
        motor.sensor_direction = kDirection;
        motor.zero_electric_angle = NOT_SET;
        if (!holdingPosition) motor.enable();
        const bool aligned = motor.initFOC();

        const float angle = motor.zero_electric_angle;
        const Direction direction = motor.sensor_direction;
        const bool valid = aligned && encoder.rejectedUpdates == 0 && angle >= 0.0f && angle < kTurn &&
                           direction != Direction::UNKNOWN;
        if (!valid) {
            Serial.printf("Trial %d failed (initFOC=%d, rejected encoder updates=%u).\n",
                          i + 1, static_cast<int>(aligned), encoder.rejectedUpdates);
        } else {
            trials[i].angle = angle;
            trials[i].direction = direction;
            Serial.printf("Trial %d measured %.6f rad (%.3f electrical degrees), %s.\n",
                          i + 1, angle, angle * kDegreesPerRad, directionName(direction));
        }
        if (i + 1 == kTrials || kMoveAngleDegrees == 0.0f) {
            motor.disable();
            holdingPosition = false;
            if (i + 1 < kTrials) delay(kBetweenTrialsMs);
            continue;
        }

        if (!valid || !advanceMotor()) {
            motor.disable();
            Serial.println("Stopped before the next trial. Could not confirm the forward move.");
            break;
        }
        holdingPosition = true;
    }
    Serial.printf("Attempted %d/%d alignments.\n", attempted, kTrials);
    reportTrials(trials, attempted);
    Serial.println("Send t to run the alignment test again.");
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Starting Up!");
    if (kMiso < 0 || kMosi < 0 || kCs < 0 || kPwmA < 0 || kPwmB < 0 || kPwmC < 0 ||
        kPolePairs <= 0 || kAlignmentVolts <= 0.0f || kSupplyVolts < kAlignmentVolts) {
        Serial.println("Set the SPI and PWM pins, pole pairs, and voltages at the top of the sketch.");
        return;
    }

    SPI.begin(kSck, kMiso, kMosi, kCs);
    gpio_set_drive_capability(static_cast<gpio_num_t>(kSck), GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability(static_cast<gpio_num_t>(kMosi), GPIO_DRIVE_CAP_0);
    encoder.init(&SPI);
    gpio_set_drive_capability(static_cast<gpio_num_t>(kCs), GPIO_DRIVE_CAP_0);
    if (encoder.hasError()) {
        Serial.println("MT6816 initialization failed.");
        return;
    }

    driver.voltage_power_supply = kSupplyVolts;
    if (!driver.init()) {
        Serial.println("3PWM driver initialization failed.");
        return;
    }
    motor.linkDriver(&driver);
    motor.linkSensor(&encoder);
    motor.voltage_sensor_align = kAlignmentVolts;
    const bool initialized = motor.init();
    motor.disable();
    if (!initialized) {
        Serial.println("Motor initialization failed.");
        return;
    }
    ready = true;
    Serial.println("Send t to run the alignment test. The motor will move.");
}

void loop() {
    if (ready && Serial.available() && Serial.read() == 't') runAlignments();
    delay(10);
}
