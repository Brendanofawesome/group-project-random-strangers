// Local fork of Arduino-ESP32 3.3.12; modified 2026-11-30.
// Public symbols are prefixed c3local_; C3 RX is dispatched before repeated-start TX.
// Copyright 2015-2021 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at

//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include "soc/soc_caps.h"
#if SOC_I2C_SUPPORT_SLAVE

#ifdef __cplusplus
extern "C" {
#endif

#include "stdbool.h"
#include "stdint.h"
#include "stddef.h"
#include "esp_err.h"

// Maximum time without bus progress and maximum task-side wait, in milliseconds.
#ifndef C3LOCAL_I2C_BUS_TIMEOUT_MS
#define C3LOCAL_I2C_BUS_TIMEOUT_MS 50U
#endif

// Software timeout reasons in last_timeout_mask. Low bits are I2C interrupt bits.
#define C3LOCAL_I2C_TIMEOUT_REQUEST (1UL << 29)
#define C3LOCAL_I2C_TIMEOUT_SCL_LOW (1UL << 30)
#define C3LOCAL_I2C_TIMEOUT_SDA_LOW (1UL << 31)

typedef struct {
  uint32_t revision;
  uint32_t interrupts;
  uint32_t read_events;
  uint32_t read_callbacks;
  uint32_t receive_callbacks;
  uint32_t complete_events;
  uint32_t queue_failures;
  uint32_t last_rx_length;
  uint32_t last_rx_first;
  uint32_t tx_calls;
  uint32_t last_tx_requested;
  uint32_t last_tx_written;
  uint32_t last_tx_prefix;
  uint32_t last_tx_free_before;
  uint32_t last_tx_free_after;
  uint32_t last_interrupt_mask;
  uint32_t last_interrupt_status;
  uint32_t hw_ctr;
  uint32_t hw_status;
  uint32_t hw_fifo_state;
  uint32_t hw_interrupt_raw;
  uint32_t hw_interrupt_enable;
  uint32_t hw_stretch;
  uint32_t timeout_events;
  uint32_t recoveries;
  uint32_t last_timeout_status;
  uint32_t last_timeout_mask;
  int8_t scl_level;
  int8_t sda_level;
  uint32_t aborted_transfers;
  bool isolated;
} c3local_i2c_diagnostics_t;

bool c3local_i2cGetDiagnostics(uint8_t num, c3local_i2c_diagnostics_t *out);

typedef void (*c3local_request_cb_t)(uint8_t num, void *arg);
typedef void (*c3local_receive_cb_t)(uint8_t num, uint8_t *data, size_t len, bool stop, void *arg);
esp_err_t c3local_i2cSlaveAttachCallbacks(uint8_t num, c3local_request_cb_t request_callback, c3local_receive_cb_t receive_callback, void *arg);

esp_err_t c3local_i2cSlaveInit(uint8_t num, int sda, int scl, uint16_t slaveID, uint32_t frequency, size_t rx_len, size_t tx_len);
// A teardown timeout can leave the pads isolated while a callback finishes.
esp_err_t c3local_i2cSlaveDeinit(uint8_t num);
// TX returns the number of bytes accepted within the time and buffer limits.
// A timeout_ms of zero tries the mutex without waiting.
size_t c3local_i2cSlaveWrite(uint8_t num, const uint8_t *buf, uint32_t len, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* SOC_I2C_SUPPORT_SLAVE */
