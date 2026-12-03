#pragma once

// Updates accept a target relative to axis zero in radians, or NaN for no write.
bool initializeYaw();
void updateYaw(float newTargetAngle);
bool initializePitchBldc();
void updatePitchBldc(float newTargetAngle);
bool initializePitchStepper();
void updatePitchStepper(float newTargetAngle);
