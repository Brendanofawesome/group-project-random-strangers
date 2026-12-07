#include <SimpleFOC.h>
#include <SPI.h>
#include <cmath>
#include "../../Gimbal_Controller/MT6816.h"
#include "../../Gimbal_Controller/MT6816.cpp"

constexpr int kSck = 0;
constexpr int kMiso = 1;
constexpr int kMosi = 3;
constexpr int kChipSelect = 4;
constexpr int kPwmA = 10;
constexpr int kPwmB = 20;
constexpr int kPwmC = 21;
constexpr int kEnable = 7;  
constexpr float kSupplyVolts = 11.0f;
constexpr float kTestVolts = 2.0f; 
constexpr uint32_t kSpiHz = 500000;

constexpr float kTwoPi = 6.28318530718f;
constexpr int kElectricalTurns = 5;
constexpr int kStepsPerTurn = 200;
constexpr int kSweepSteps = kElectricalTurns * kStepsPerTurn;

MT6816_custom encoder(kChipSelect, kSpiHz);
BLDCDriver3PWM driver(kPwmA, kPwmB, kPwmC, kEnable);
BLDCMotor motor(1);  // setPhaseVoltage() takes electrical radians directly.
bool ready = false;

bool readAngle(float& angle) {
  encoder.update();
  angle = encoder.getAngle();
  return !encoder.hasError() && std::isfinite(angle);
}

bool sweep(bool reverse, float& angle) {
  for (int step = 1; step <= kSweepSteps; ++step) {
    const int index = reverse ? kSweepSteps - step : step;
    motor.setPhaseVoltage(kTestVolts, 0.0f, index * (kTwoPi / kStepsPerTurn));
    delay(20);
    if (!readAngle(angle)) return false;
  }
  delay(250);
  return readAngle(angle);
}

void runTest() {
  float start = 0.0f;
  float middle = 0.0f;
  float end = 0.0f;

  driver.enable();
  motor.setPhaseVoltage(kTestVolts, 0.0f, 0.0f);
  delay(500);
  const bool valid = readAngle(start) && sweep(false, middle) && sweep(true, end);
  driver.disable();

  if (!valid) {
    Serial.println("Test stopped because an encoder read failed.");
    return;
  }

  const float forward = middle - start;
  const float reverse = end - middle;
  Serial.printf("Mechanical travel: forward %+.2f deg, reverse %+.2f deg\n",
                forward * 360.0f / kTwoPi, reverse * 360.0f / kTwoPi);
  if (std::fabs(forward) < 0.01f || std::fabs(reverse) < 0.01f || forward * reverse >= 0.0f) {
    Serial.println("Inconclusive. Check that the rotor followed the sweep in both directions.");
    return;
  }

  const float electricalTravel = kElectricalTurns * kTwoPi;
  const float forwardPairs = electricalTravel / std::fabs(forward);
  const float reversePairs = electricalTravel / std::fabs(reverse);
  Serial.printf("Estimated pole pairs: forward %.3f, reverse %.3f\n", forwardPairs, reversePairs);
}

void setup() {
  Serial.begin(115200);
  if (kMiso < 0 || kMosi < 0 || kChipSelect < 0 || kPwmA < 0 || kPwmB < 0 || kPwmC < 0 ||
      kTestVolts <= 0.0f || kSupplyVolts < 2.0f * kTestVolts) {
    Serial.println("Set the SPI pins, PWM pins, and motor supply voltage at the top of the sketch.");
    return;
  }
  delay(500);
  Serial.println("Starting Up!");

  SPI.begin(kSck, kMiso, kMosi, kChipSelect);
  encoder.init(&SPI);
  if (encoder.hasError()) {
    Serial.println("MT6816 initialization failed.");
    return;
  }

  driver.voltage_power_supply = kSupplyVolts;
  if (!driver.init()) {
    Serial.println("3PWM driver initialization failed.");
    return;
  }
  driver.disable();
  motor.linkDriver(&driver);
  motor.foc_modulation = FOCModulationType::SinePWM;
  ready = true;
  Serial.println("Send t to run the pole-pair test.");
}

void loop() {
  if (ready && Serial.available() && Serial.read() == 't') runTest();
  delay(10);
}
