#include <Arduino.h>
#include <cstring>
#include <cmath>

#include "I2C_Driver.h"
#include "config.h"

#if defined(CONFIG_IDF_TARGET_ESP32C3) //use the custom hal that fixes repeated starts on the esp32c3
    #include "../common/C3I2C_peripheral/c3_i2c_peripheral_include_helper.h"
    #undef Wire
    #define Wire C3Wire
    #pragma message("Using ESP32-C3 Specific Fix for I2C")
#else
    #include <Wire.h>
#endif

// Implementation of the I2C driver functions
// Initialize I2C: Configure its device address and register callbacks
// Receive data: Process register selections and writes from Jetson
// Send data: Return requested register values to Jetson

// Variables to store register data=-
static bool ready = 0;
static float currentAngle = 0.0f;
static float targetAngle = 0.0f;
static bool targetPending = false;

// Register currently selected by Jetson
static uint8_t selectedRegister = I2C_ADDRESS_MAP::READY;

// Protect shared variables accessed by different ESP32 tasks
static portMUX_TYPE registerMutex = portMUX_INITIALIZER_UNLOCKED;

// Ensure float is exactly 4 bytes
static_assert(sizeof(float) == 4, "Expected 4-byte float");


// Callback: Jetson WRITES to ESP32
static void receiveEvent(int numBytes) {
    //Serial.printf("I2C Write Recieved\n");

    // Make sure at least one byte was received
    if (numBytes < 1) return;

    // First byte is the register address
    uint8_t reg = Wire.read();
    //Serial.printf("I2C Write for %02x\n", reg);
    numBytes--;

    // Store which register Jetson selected
    portENTER_CRITICAL(&registerMutex);
    selectedRegister = reg;
    portEXIT_CRITICAL(&registerMutex);

    // If only the register address was sent,
    // Jetson is selecting a register for reading.
    if (numBytes == 0) return;

    // Check if Jetson is writing to TARGET_ANGLE
    if (reg == I2C_ADDRESS_MAP::TARGET_ANGLE && numBytes == sizeof(float)) {

        uint8_t bytes[4];

        // Read the 4 data bytes
        for (int i = 0; i < 4; i++) {
            bytes[i] = Wire.read();
        }

        // Convert received bytes into a float
        float value;
        memcpy(&value, bytes, sizeof(value));

        // Only store valid finite values
        if (std::isfinite(value)) {
            portENTER_CRITICAL(&registerMutex);
            targetAngle = value;
            targetPending = true;
            portEXIT_CRITICAL(&registerMutex);
        }
    }

    // Discard any remaining or invalid bytes
    while (Wire.available()) {
        Wire.read();
    }
}


// Callback: Jetson READS from ESP32
static void requestEvent() {
    //Serial.printf("I2C Write Recieved for %02x\n", selectedRegister);

    // Take a consistent snapshot of the selected register
    portENTER_CRITICAL(&registerMutex);
    float currentAngleSnapshot = currentAngle;
    float targetAngleSnapshot = targetAngle;
    uint8_t readySnapshot = ready;

    uint8_t reg = selectedRegister;

    portEXIT_CRITICAL(&registerMutex);

    // Check which register Jetson selected
    switch (reg) {

        case I2C_ADDRESS_MAP::CURRENT_ANGLE:
            // Send 4 bytes containing currentAngle
            Wire.write((const uint8_t*)&currentAngleSnapshot, sizeof(currentAngleSnapshot));
            break;
        case I2C_ADDRESS_MAP::CURRENT_ANGLE + 1:
            Wire.write((const uint8_t*)&currentAngleSnapshot + 1, sizeof(currentAngleSnapshot) - 1);
            break;
        case I2C_ADDRESS_MAP::CURRENT_ANGLE + 2:
            Wire.write((const uint8_t*)&currentAngleSnapshot + 2, sizeof(currentAngleSnapshot) - 2);
            break;
        case I2C_ADDRESS_MAP::CURRENT_ANGLE + 3:
            Wire.write((const uint8_t*)&currentAngleSnapshot + 3, sizeof(currentAngleSnapshot) - 3);
            break;

        case I2C_ADDRESS_MAP::TARGET_ANGLE:
            // Send the stored target angle as 4 bytes
            Wire.write((const uint8_t*)&targetAngleSnapshot, sizeof(targetAngleSnapshot));
            break;
        case I2C_ADDRESS_MAP::TARGET_ANGLE + 1:
            Wire.write((const uint8_t*)&targetAngleSnapshot, sizeof(targetAngleSnapshot) - 1);
            break;
        case I2C_ADDRESS_MAP::TARGET_ANGLE + 2:
            Wire.write((const uint8_t*)&targetAngleSnapshot, sizeof(targetAngleSnapshot) - 2);
            break;
        case I2C_ADDRESS_MAP::TARGET_ANGLE + 3:
            Wire.write((const uint8_t*)&targetAngleSnapshot, sizeof(targetAngleSnapshot) - 3);
            break;

        case I2C_ADDRESS_MAP::READY:

            // Send the 1-byte status value
            Wire.write(readySnapshot);
            break;

        default:

            // Unknown register selected
            Wire.write((uint8_t)0xFF);
            break;
    }
}


// Initialize ESP32 as an I2C target
bool initialize_i2c() {

    // Register callback for incoming writes
    Wire.onReceive(receiveEvent);

    // Register callback for incoming reads
    Wire.onRequest(requestEvent);

    // Initialize I2C using config.h settings
    return Wire.begin(
        IS_PITCH ? PITCH_I2C_ADDRESS : YAW_I2C_ADDRESS,
        SDA_PIN,
        SCL_PIN,
        I2C_FREQUENCY
    );
}

// Update current angle from the sensor
void setI2CCurrentAngle(const float& angle) {
    // Only store valid angle measurements
    if (!std::isfinite(angle)) return;

    portENTER_CRITICAL(&registerMutex);
    currentAngle = angle;
    portEXIT_CRITICAL(&registerMutex);
}

float getI2CTargetAngle() {
    portENTER_CRITICAL(&registerMutex);
    float angle = targetAngle;
    portEXIT_CRITICAL(&registerMutex);
    return angle;
}

bool takeI2CTargetAngle(float& angle) {
    portENTER_CRITICAL(&registerMutex);
    const bool pending = targetPending;
    if (pending) {
        angle = targetAngle;
        targetPending = false;
    }
    portEXIT_CRITICAL(&registerMutex);
    return pending;
}

void setI2CTargetAngle(const float& angle) {
    portENTER_CRITICAL(&registerMutex);
    if (!targetPending) targetAngle = angle;
    portEXIT_CRITICAL(&registerMutex);
}

void setReady(bool readyValue) {
    portENTER_CRITICAL(&registerMutex);
    ready = readyValue;
    portEXIT_CRITICAL(&registerMutex);
}
