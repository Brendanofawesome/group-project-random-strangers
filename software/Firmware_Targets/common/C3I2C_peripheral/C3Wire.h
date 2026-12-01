// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "sdkconfig.h"
#include "esp_arduino_version.h"
#include "c3_i2c_peripheral_hal.h"

#if !CONFIG_IDF_TARGET_ESP32C3
#error "This local I2C backend is for ESP32-C3 only."
#endif
#if ESP_ARDUINO_VERSION != ESP_ARDUINO_VERSION_VAL(3, 3, 12)
#error "This local HAL is pinned to Arduino-ESP32 3.3.12; review it before changing core versions."
#endif

// Slave-only adapter; supports the subset of Wire used by I2C_Driver.cpp.
// Use this as the sole owner of I2C controller 0.
class C3WireSlave {
public:
    using ReceiveCallback = void (*)(int);
    using RequestCallback = void (*)();

    C3WireSlave() = default;
    C3WireSlave(const C3WireSlave&) = delete;
    C3WireSlave& operator=(const C3WireSlave&) = delete;

    bool begin(uint8_t address, int sda, int scl, uint32_t frequency = 100000);
    bool end();
    bool getDiagnostics(c3local_i2c_diagnostics_t& out) const;
    void onReceive(ReceiveCallback callback) { receive_callback_ = callback; }
    void onRequest(RequestCallback callback) { request_callback_ = callback; }

    int available() const;
    int read();
    size_t write(uint8_t byte);
    size_t write(const uint8_t* data, size_t length);

private:
    static constexpr size_t buffer_size_ = 128;
    static void receive_thunk(uint8_t port, uint8_t* data, size_t length,
                              bool stop, void* argument);
    static void request_thunk(uint8_t port, void* argument);

    ReceiveCallback receive_callback_ = nullptr;
    RequestCallback request_callback_ = nullptr;
    const uint8_t* rx_data_ = nullptr;
    size_t rx_length_ = 0;
    size_t rx_index_ = 0;
    uint8_t tx_data_[buffer_size_] = {};
    size_t tx_length_ = 0;
    bool in_request_ = false;
    bool started_ = false;
};

extern C3WireSlave C3Wire;
