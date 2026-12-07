// SPDX-License-Identifier: Apache-2.0
#include "C3Wire.h"
#include "c3_i2c_peripheral_hal.h"
#include <string.h>

C3WireSlave C3Wire;

bool C3WireSlave::begin(uint8_t address, int sda, int scl, uint32_t frequency) {
    if (started_ || address < 0x08 || address > 0x77) return false;

    if (c3local_i2cSlaveAttachCallbacks(0, request_thunk, receive_thunk, this) != ESP_OK) {
        return false;
    }
    started_ = c3local_i2cSlaveInit(
        0, sda, scl, address, frequency, buffer_size_, buffer_size_
    ) == ESP_OK;
    return started_;
}

bool C3WireSlave::end() {
    if (!started_) return true;
    if (c3local_i2cSlaveDeinit(0) != ESP_OK) return false;
    started_ = false;
    rx_data_ = nullptr;
    rx_length_ = rx_index_ = tx_length_ = 0;
    in_request_ = false;
    return true;
}

int C3WireSlave::available() const {
    return static_cast<int>(rx_length_ - rx_index_);
}

int C3WireSlave::read() {
    if (!rx_data_ || rx_index_ >= rx_length_) return -1;
    return rx_data_[rx_index_++];
}

size_t C3WireSlave::write(uint8_t byte) {
    return write(&byte, 1);
}

size_t C3WireSlave::write(const uint8_t* data, size_t length) {
    if (!in_request_ || !data || length == 0) return 0;
    const size_t space = buffer_size_ - tx_length_;
    if (length > space) length = space;
    memcpy(tx_data_ + tx_length_, data, length);
    tx_length_ += length;
    return length;
}

void C3WireSlave::receive_thunk(uint8_t, uint8_t* data, size_t length,
                               bool, void* argument) {
    auto& self = *static_cast<C3WireSlave*>(argument);
    self.rx_data_ = data;
    self.rx_length_ = data ? length : 0;
    self.rx_index_ = 0;
    if (self.receive_callback_ && self.rx_length_ != 0) {
        self.receive_callback_(static_cast<int>(self.rx_length_));
    }
    // The HAL owns data and frees it after this callback returns.
    self.rx_data_ = nullptr;
    self.rx_length_ = self.rx_index_ = 0;
}

void C3WireSlave::request_thunk(uint8_t, void* argument) {
    auto& self = *static_cast<C3WireSlave*>(argument);
    self.tx_length_ = 0;
    self.in_request_ = true;
    if (self.request_callback_) self.request_callback_();
    self.in_request_ = false;
    if (self.tx_length_ != 0) {
        c3local_i2cSlaveWrite(0, self.tx_data_, self.tx_length_, 50);
    }
}

bool C3WireSlave::getDiagnostics(c3local_i2c_diagnostics_t& out) const {
    return c3local_i2cGetDiagnostics(0, &out);
}
