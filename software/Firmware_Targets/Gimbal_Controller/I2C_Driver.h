
#pragma once

#include <stdint.h>
// Function declarations for the I2C driver

// Initialize ESP32 as an I2C target
// Returns true if initialization is successful, false otherwise
bool initialize_i2c();

// Update the current angle from the sensor
// angle: the current angle measured by the sensor, in radians
void setI2CCurrentAngle(const float& angle);

// Get the current target angle set by the Jetson
// Returns the target angle in radians
float getI2CTargetAngle();

// Take the newest host write once. Leaves angle unchanged if none is pending.
bool takeI2CTargetAngle(float& angle);

// Publish the accepted target unless a newer host write is waiting.
void setI2CTargetAngle(const float& angle);

// Update the axis-ready bit
void setReady(bool ready);

