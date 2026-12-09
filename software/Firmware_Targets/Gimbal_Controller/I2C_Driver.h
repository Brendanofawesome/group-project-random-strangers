
#pragma once

#include <stdint.h>
// Function declarations for the I2C driver

// Initialize ESP32 as an I2C target
// Returns true if initialization is successful, false otherwise
bool initialize_i2c();

// Publish an offset-relative measurement wrapped into [0, 2pi).
void setI2CCurrentAngle(const float& angle);

// Wrap a yaw command into [0, 2pi) or clamp pitch to [0, 2pi].
// Non-finite inputs are returned for the caller to reject.
float normalizeI2CTargetAngle(float angle);

// Read the normalized target without consuming a pending Jetson command.
float getI2CTargetAngle();

// Consume the latest Jetson command once. Leave angle untouched if none is pending.
bool takeI2CTargetAngle(float& angle);

// Publish a firmware target while preserving any pending Jetson command.
void setI2CTargetAngle(const float& angle);

// Update the initialization-ready bit
void setReady(bool ready);

#if defined(CONFIG_IDF_TARGET_ESP32C3)
// Print debug
void printDebug(char* input);
#endif
