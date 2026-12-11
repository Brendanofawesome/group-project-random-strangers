// Copyright 2015-2021 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "sdkconfig.h"
#include "esp_arduino_version.h"
#if !CONFIG_IDF_TARGET_ESP32C3
#error "Local HAL supports ESP32-C3 only"
#endif
#if ESP_ARDUINO_VERSION != ESP_ARDUINO_VERSION_VAL(3, 3, 12)
#error "Local HAL requires Arduino-ESP32 3.3.12"
#endif

#include <stdlib.h>
#include <string.h>
#include "c3_i2c_peripheral_hal.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_intr_alloc.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp32-hal-periman.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "hal/clk_gate_ll.h"
#include "hal/gpio_ll.h"
#include "hal/i2c_ll.h"
#include "soc/gpio_sig_map.h"
#include "soc/i2c_reg.h"
#include "soc/periph_defs.h"

#define I2C_TIMEOUT_INTERRUPTS (I2C_TIME_OUT_INT_ENA | I2C_SCL_ST_TO_INT_ENA | I2C_SCL_MAIN_ST_TO_INT_ENA)
#define I2C_INTERRUPT_MASK (I2C_LL_INTR_MASK | I2C_SLAVE_STRETCH_INT_ENA)
#define I2C_HARDWARE_TIMEOUT_EXPONENT 20
#define I2C_WATCHDOG_SAMPLE_US 1000U
#define I2C_RECOVERY_POLL_MS 10U
#define I2C_TIMEOUT_US ((int64_t)C3LOCAL_I2C_BUS_TIMEOUT_MS * 1000)
#define I2C_EVENT_QUEUE_LEN 16

_Static_assert(C3LOCAL_I2C_BUS_TIMEOUT_MS > 0 && C3LOCAL_I2C_BUS_TIMEOUT_MS <= 60000,
               "I2C bus timeout must be between 1 and 60000 ms");

typedef enum {
  I2C_EVENT_RX,
  I2C_EVENT_TX,
  I2C_EVENT_WAKE
} i2c_event_kind_t;

typedef struct {
  i2c_event_kind_t kind;
  size_t length;
  uint32_t generation;
  bool stop;
} i2c_event_t;

enum {
  I2C_STRETCH_MASTER_READ,
  I2C_STRETCH_TX_EMPTY,
  I2C_STRETCH_RX_FULL
};

typedef struct {
  i2c_dev_t *dev;
  int sda;
  int scl;
  bool owns_sda;
  bool owns_scl;
  intr_handle_t interrupt;
  gptimer_handle_t timer;
  bool timer_enabled;
  bool timer_running;
  TaskHandle_t worker;
  QueueHandle_t events;
  uint8_t *tx;
  uint8_t *rx_scratch;
  RingbufHandle_t rx;
  SemaphoreHandle_t lock;
  StaticSemaphore_t lock_storage;
  size_t rx_length;
  size_t rx_capacity;
  size_t tx_capacity;
  size_t tx_next;
  size_t tx_length;
  c3local_request_cb_t request_callback;
  c3local_receive_cb_t receive_callback;
  void *arg;
  volatile bool connected;
  volatile bool recovering;
  volatile bool stopping;
  volatile bool worker_quiescent;
  bool read_pending;
  bool tx_primed;
  uint32_t generation;
  uint32_t callback_generation;
  int64_t read_since;
  int64_t scl_low_since;
  int64_t sda_low_since;
  int64_t idle_since;
} i2c_slave_t;

static DRAM_ATTR i2c_slave_t bus = {.dev = &I2C0, .sda = -1, .scl = -1};
static DRAM_ATTR c3local_i2c_diagnostics_t diag = {.revision = 9};
static portMUX_TYPE bus_mux = portMUX_INITIALIZER_UNLOCKED;

static TickType_t wait_ticks(uint32_t ms) {
  // Round up when the RTOS tick is coarser than the requested wait.
  return (TickType_t)(((uint64_t)ms * configTICK_RATE_HZ + 999U) / 1000U);
}

static bool take_lock(uint32_t ms) {
  portENTER_CRITICAL(&bus_mux);
  if (bus.lock == NULL) {
    bus.lock = xSemaphoreCreateMutexStatic(&bus.lock_storage);
  }
  portEXIT_CRITICAL(&bus_mux);
  return bus.lock != NULL && xSemaphoreTake(bus.lock, wait_ticks(ms)) == pdTRUE;
}

static void IRAM_ATTR release_outputs(void) {
  // Select GPIO_ENABLE as the OE source after clearing both enable bits.
  // This removes even a wedged I2C peripheral's ability to drive these pads.
  gpio_ll_output_disable(&GPIO, bus.scl);
  gpio_ll_output_disable(&GPIO, bus.sda);
  GPIO.func_out_sel_cfg[bus.scl].oen_inv_sel = 0;
  GPIO.func_out_sel_cfg[bus.sda].oen_inv_sel = 0;
  GPIO.func_out_sel_cfg[bus.scl].oen_sel = 1;
  GPIO.func_out_sel_cfg[bus.sda].oen_sel = 1;
  bus.connected = false;
}

static void IRAM_ATTR abort_transfer(uint32_t timeout_mask) {
  release_outputs();
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, I2CEXT0_SCL_IN_IDX, false);
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, I2CEXT0_SDA_IN_IDX, false);
  bus.dev->int_ena.val = 0;
  bus.dev->int_clr.val = I2C_INTERRUPT_MASK;
  bus.dev->scl_stretch_conf.slave_scl_stretch_clr = 1;
  bus.dev->ctr.fsm_rst = 1;
  bus.read_pending = false;
  bus.tx_primed = false;
  ++bus.generation;
  bus.idle_since = -1;
  bus.recovering = true;
  ++diag.aborted_transfers;
  if (timeout_mask) {
    ++diag.timeout_events;
    diag.last_timeout_mask = timeout_mask;
    diag.last_timeout_status = bus.dev->sr.val;
  }
}

static bool IRAM_ATTR watchdog_alarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *event, void *arg) {
  (void)timer;
  (void)event;
  (void)arg;
  if (!bus.connected && !bus.recovering) {
    return false;
  }

  // This ISR runs at the same priority as the I2C ISR. Task-side changes
  // to the pins and deadlines are protected by bus_mux on the single-core C3.
  const int64_t now = esp_timer_get_time();
  const bool scl_high = gpio_ll_get_level(&GPIO, bus.scl);
  const bool sda_high = gpio_ll_get_level(&GPIO, bus.sda);

  if (bus.recovering) {
    if (!scl_high || !sda_high) {
      bus.idle_since = -1;
    } else if (bus.idle_since < 0) {
      bus.idle_since = now;
    }
    return false;
  }

  if (scl_high || bus.scl_low_since < 0) {
    bus.scl_low_since = scl_high ? -1 : now;
  }
  if (sda_high || bus.sda_low_since < 0) {
    bus.sda_low_since = sda_high ? -1 : now;
  }

  uint32_t timeout = 0;
  if (bus.read_pending && now - bus.read_since >= I2C_TIMEOUT_US) {
    timeout |= C3LOCAL_I2C_TIMEOUT_REQUEST;
  }
  if (bus.scl_low_since >= 0 && now - bus.scl_low_since >= I2C_TIMEOUT_US) {
    timeout |= C3LOCAL_I2C_TIMEOUT_SCL_LOW;
  }
  if (bus.sda_low_since >= 0 && now - bus.sda_low_since >= I2C_TIMEOUT_US) {
    timeout |= C3LOCAL_I2C_TIMEOUT_SDA_LOW;
  }
  if (timeout) {
    abort_transfer(timeout);
  }
  return false;
}

static esp_err_t start_watchdog(void) {
  const gptimer_config_t config = {
    .clk_src = GPTIMER_CLK_SRC_DEFAULT,
    .direction = GPTIMER_COUNT_UP,
    .resolution_hz = 1000000,
    .intr_priority = 1,
  };
  const gptimer_event_callbacks_t callbacks = {.on_alarm = watchdog_alarm};
  const gptimer_alarm_config_t alarm = {
    .alarm_count = I2C_WATCHDOG_SAMPLE_US,
    .reload_count = 0,
    .flags.auto_reload_on_alarm = true,
  };
  esp_err_t err = gptimer_new_timer(&config, &bus.timer);
  if (err != ESP_OK) return err;
  err = gptimer_register_event_callbacks(bus.timer, &callbacks, NULL);
  if (err != ESP_OK) return err;
  err = gptimer_set_alarm_action(bus.timer, &alarm);
  if (err != ESP_OK) return err;
  err = gptimer_enable(bus.timer);
  if (err != ESP_OK) return err;
  bus.timer_enabled = true;
  err = gptimer_start(bus.timer);
  bus.timer_running = err == ESP_OK;
  return err;
}

static void connect_bus(void) {
  i2c_dev_t *dev = bus.dev;
  dev->int_ena.val = 0;
  i2c_ll_master_fsm_rst(dev);
  i2c_ll_txfifo_rst(dev);
  i2c_ll_rxfifo_rst(dev);

  // Byte-ACK stretching is unused. Keep its enable bit clear.
  typeof(dev->scl_stretch_conf) stretch = {.val = 0};
  stretch.stretch_protect_num = 0x3ff;
  stretch.slave_scl_stretch_en = 1;
  stretch.slave_scl_stretch_clr = 1;
  dev->scl_stretch_conf.val = stretch.val;
  i2c_ll_update(dev);
  i2c_ll_start_trans(dev);
  dev->int_clr.val = I2C_INTERRUPT_MASK;

  esp_rom_gpio_connect_in_signal(bus.sda, I2CEXT0_SDA_IN_IDX, false);
  esp_rom_gpio_connect_in_signal(bus.scl, I2CEXT0_SCL_IN_IDX, false);
  esp_rom_gpio_connect_out_signal(bus.sda, I2CEXT0_SDA_OUT_IDX, false, false);
  esp_rom_gpio_connect_out_signal(bus.scl, I2CEXT0_SCL_OUT_IDX, false, false);
  gpio_ll_output_enable(&GPIO, bus.sda);
  gpio_ll_output_enable(&GPIO, bus.scl);
  bus.scl_low_since = -1;
  bus.sda_low_since = -1;
  bus.connected = true;
  bus.recovering = false;
  dev->int_ena.val = I2C_LL_SLAVE_RX_INT | I2C_SLAVE_STRETCH_INT_ENA | I2C_TIMEOUT_INTERRUPTS |
                     I2C_DET_START_INT_ENA | I2C_RXFIFO_OVF_INT_ENA | I2C_TXFIFO_OVF_INT_ENA;
}

static bool drain_rx(BaseType_t *woken) {
  uint32_t count;
  i2c_ll_get_rxfifo_cnt(bus.dev, &count);
  if (count == 0) return true;
  uint8_t bytes[SOC_I2C_FIFO_LEN];
  if (count > sizeof(bytes) || count > bus.rx_capacity - bus.rx_length) return false;
  i2c_ll_read_rxfifo(bus.dev, bytes, count);
  if (xRingbufferSendFromISR(bus.rx, bytes, count, woken) != pdTRUE) {
    ++diag.queue_failures;
    return false;
  }
  bus.rx_length += count;
  // A batch of received bytes is evidence of progress, even when the
  // 1 ms pin samples keep landing on the low phase of otherwise valid data.
  bus.scl_low_since = -1;
  bus.sda_low_since = -1;
  return true;
}

static bool queue_rx(bool stop, BaseType_t *woken) {
  if (bus.rx_length == 0) return true;
  const i2c_event_t event = {.kind = I2C_EVENT_RX, .length = bus.rx_length, .stop = stop};
  if (xQueueSendFromISR(bus.events, &event, woken) != pdTRUE) {
    ++diag.queue_failures;
    return false;
  }
  bus.rx_length = 0;
  return true;
}

static void discard_tx(void) {
  i2c_ll_slave_disable_tx_it(bus.dev);
  i2c_ll_txfifo_rst(bus.dev);
  bus.tx_next = 0;
  bus.tx_length = 0;
}

static bool refill_tx(void) {
  uint32_t free_slots;
  i2c_ll_get_txfifo_len(bus.dev, &free_slots);
  const size_t available = bus.tx_length - bus.tx_next;
  const size_t count = available < free_slots ? available : free_slots;
  if (count != 0) {
    i2c_ll_write_txfifo(bus.dev, bus.tx + bus.tx_next, count);
    bus.tx_next += count;
    bus.scl_low_since = -1;
    bus.sda_low_since = -1;
  }
  if (bus.tx_next == bus.tx_length) {
    i2c_ll_slave_disable_tx_it(bus.dev);
  }
  return free_slots - count < SOC_I2C_FIFO_LEN;
}

static void slave_isr(void *arg) {
  (void)arg;
  i2c_dev_t *dev = bus.dev;
  uint32_t active;
  i2c_ll_get_intr_mask(dev, &active);
  if (!active) return;
  const typeof(dev->sr) status = {.val = dev->sr.val};
  const bool master_read = status.slave_rw;
  const uint32_t stretch = status.stretch_cause;
  dev->int_clr.val = active;
  ++diag.interrupts;
  diag.last_interrupt_mask = active;
  diag.last_interrupt_status = status.val;

  BaseType_t woken = pdFALSE;
  if (active & I2C_TIMEOUT_INTERRUPTS) {
    abort_transfer(active & I2C_TIMEOUT_INTERRUPTS);
    return;
  }

  if (active & (I2C_RXFIFO_OVF_INT_ENA | I2C_TXFIFO_OVF_INT_ENA)) {
    goto abort;
  }
  // Capture a short write at repeated START, before the next address
  // can change the RX FIFO state. A plain START normally has no RX data.
  if ((active & (I2C_DET_START_INT_ENA | I2C_RXFIFO_WM_INT_ENA | I2C_TRANS_COMPLETE_INT_ENA)) && !drain_rx(&woken)) {
    goto abort;
  }

  if (active & I2C_TRANS_COMPLETE_INT_ENA) {
    ++diag.complete_events;
    if (!queue_rx(!master_read, &woken)) goto abort;
    if (master_read) {
      bus.read_pending = false;
      bus.tx_primed = false;
      dev->int_ena.val |= I2C_SLAVE_STRETCH_INT_ENA;
      ++bus.generation;
      discard_tx();
      // Rearm manual slave TX after an early NACK.
      i2c_ll_start_trans(dev);
    }
  }

  if (active & I2C_SLAVE_STRETCH_INT_ENA) {
    switch (stretch) {
      case I2C_STRETCH_MASTER_READ: {
        ++diag.read_events;
        // Also drain here in case START and the address match were coalesced.
        // Queue the write first so the application can select the reply.
        if (!drain_rx(&woken) || !queue_rx(false, &woken)) goto abort;
        discard_tx();
        bus.read_since = esp_timer_get_time();
        bus.read_pending = true;
        bus.tx_primed = false;
        // The worker owns this address stretch until the reply is primed.
        // A TX-empty interrupt must not release SCL while that work is pending.
        dev->int_ena.val &= ~I2C_SLAVE_STRETCH_INT_ENA;
        const i2c_event_t tx_event = {.kind = I2C_EVENT_TX, .generation = ++bus.generation};
        if (xQueueSendFromISR(bus.events, &tx_event, &woken) != pdTRUE) {
          ++diag.queue_failures;
          goto abort;
        }
        break;
      }
      case I2C_STRETCH_TX_EMPTY: {
        if (bus.read_pending) break;
        if (bus.tx_primed && !refill_tx()) {
          // Once a reply has started, keep an empty FIFO from interrupting
          // the byte already in the shifter. Extra clocks read a released SDA.
          const uint8_t padding = 0xff;
          i2c_ll_write_txfifo(dev, &padding, 1);
        }
        dev->scl_stretch_conf.slave_scl_stretch_clr = 1;
        break;
      }
      case I2C_STRETCH_RX_FULL:
        if (!drain_rx(&woken)) goto abort;
        dev->scl_stretch_conf.slave_scl_stretch_clr = 1;
        break;
      default:
        goto abort;
    }
  } else if (active & I2C_TXFIFO_WM_INT_ENA) {
    refill_tx();
  }
  if (woken) portYIELD_FROM_ISR();
  return;

abort:
  abort_transfer(0);
  if (woken) portYIELD_FROM_ISR();
}

static size_t read_rx(uint8_t *data, size_t requested) {
  size_t copied = 0;
  while (copied < requested) {
    size_t size = 0;
    void *item = xRingbufferReceiveUpTo(bus.rx, &size, 0, requested - copied);
    if (item == NULL) break;
    if (data != NULL) memcpy(data + copied, item, size);
    vRingbufferReturnItem(bus.rx, item);
    if (size == 0) break;
    copied += size;
  }
  return copied;
}

static void finish_recovery(void) {
  if (!take_lock(0)) return;
  if (bus.recovering && !bus.stopping) {
    bus.tx_next = 0;
    bus.tx_length = 0;
    // Queued RX callbacks were serviced before this cleanup. Discard the
    // remainder of the aborted transfer while the I2C interrupt is masked.
    UBaseType_t buffered_bytes;
    vRingbufferGetInfo(bus.rx, NULL, NULL, NULL, NULL, &buffered_bytes);
    read_rx(NULL, buffered_bytes);
    bus.rx_length = 0;

    portENTER_CRITICAL(&bus_mux);
    if (bus.idle_since >= 0 && esp_timer_get_time() - bus.idle_since >= I2C_WATCHDOG_SAMPLE_US &&
        gpio_ll_get_level(&GPIO, bus.sda) && gpio_ll_get_level(&GPIO, bus.scl)) {
      connect_bus();
      ++diag.recoveries;
    }
    portEXIT_CRITICAL(&bus_mux);
  }
  xSemaphoreGive(bus.lock);
}

static void finish_request(uint32_t generation) {
  if (!bus.connected || !bus.read_pending || generation != bus.generation) return;
  if (esp_timer_get_time() - bus.read_since >= I2C_TIMEOUT_US) {
    abort_transfer(C3LOCAL_I2C_TIMEOUT_REQUEST);
  } else if (!bus.tx_primed) {
    abort_transfer(0);
  } else {
    bus.read_pending = false;
    bus.dev->int_clr.val = I2C_SLAVE_STRETCH_INT_ENA;
    bus.dev->int_ena.val |= I2C_SLAVE_STRETCH_INT_ENA;
    bus.dev->scl_stretch_conf.slave_scl_stretch_clr = 1;
  }
}

static void slave_task(void *arg) {
  (void)arg;
  while (!bus.stopping) {
    if (bus.recovering && uxQueueMessagesWaiting(bus.events) == 0) {
      finish_recovery();
    }
    i2c_event_t event;
    if (xQueueReceive(bus.events, &event, wait_ticks(I2C_RECOVERY_POLL_MS)) != pdTRUE || bus.stopping) {
      continue;
    }
    if (event.kind == I2C_EVENT_RX) {
      const size_t copied = read_rx(bus.rx_scratch, event.length);
      portENTER_CRITICAL(&bus_mux);
      const c3local_receive_cb_t callback = bus.receive_callback;
      void *callback_arg = bus.arg;
      portEXIT_CRITICAL(&bus_mux);
      if (callback != NULL && copied == event.length) {
        ++diag.receive_callbacks;
        diag.last_rx_length = copied;
        diag.last_rx_first = bus.rx_scratch[0];
        callback(0, bus.rx_scratch, copied, event.stop, callback_arg);
      }
    } else if (event.kind == I2C_EVENT_TX) {
      portENTER_CRITICAL(&bus_mux);
      const bool current = bus.connected && bus.read_pending && event.generation == bus.generation;
      const c3local_request_cb_t callback = bus.request_callback;
      void *callback_arg = bus.arg;
      if (current) bus.callback_generation = event.generation;
      portEXIT_CRITICAL(&bus_mux);
      if (!current) continue;
      if (callback != NULL) {
        ++diag.read_callbacks;
        callback(0, callback_arg);
      }
      portENTER_CRITICAL(&bus_mux);
      finish_request(event.generation);
      portEXIT_CRITICAL(&bus_mux);
    }
  }
  // After this flag the task never touches a queue, pad or callback.
  bus.worker_quiescent = true;
  vTaskSuspend(NULL);
}

static bool detach_bus(void *arg);

static esp_err_t free_resources(void) {
  // All outputs must already be released. The worker, if any, is quiescent.
  if (bus.timer_running) {
    esp_err_t err = gptimer_stop(bus.timer);
    if (err != ESP_OK) return err;
    bus.timer_running = false;
  }
  if (bus.timer_enabled) {
    esp_err_t err = gptimer_disable(bus.timer);
    if (err != ESP_OK) return err;
    bus.timer_enabled = false;
  }
  if (bus.timer != NULL) {
    esp_err_t err = gptimer_del_timer(bus.timer);
    if (err != ESP_OK) return err;
    bus.timer = NULL;
  }
  if (bus.interrupt != NULL) {
    esp_err_t err = esp_intr_free(bus.interrupt);
    if (err != ESP_OK) return err;
    bus.interrupt = NULL;
  }
  if (bus.worker != NULL) vTaskDelete(bus.worker);
  if (bus.events != NULL) vQueueDelete(bus.events);
  free(bus.tx);
  free(bus.rx_scratch);
  if (bus.rx != NULL) vRingbufferDelete(bus.rx);
  bus.worker = NULL;
  bus.events = NULL;
  bus.tx = NULL;
  bus.tx_next = 0;
  bus.tx_length = 0;
  bus.rx_scratch = NULL;
  bus.rx = NULL;

  const int sda = bus.sda;
  const int scl = bus.scl;
  bus.sda = -1;
  bus.scl = -1;
  if (bus.owns_sda) perimanClearPinBus(sda);
  if (bus.owns_scl) perimanClearPinBus(scl);
  bus.owns_sda = false;
  bus.owns_scl = false;
  bus.rx_length = 0;
  bus.worker_quiescent = false;
  bus.stopping = false;
  return ESP_OK;
}

static bool detach_bus(void *arg) {
  (void)arg;
  return bus.sda < 0 || c3local_i2cSlaveDeinit(0) == ESP_OK;
}

esp_err_t c3local_i2cSlaveAttachCallbacks(uint8_t num, c3local_request_cb_t request_callback,
                                        c3local_receive_cb_t receive_callback, void *arg) {
  if (num != 0) return ESP_ERR_INVALID_ARG;
  if (!take_lock(C3LOCAL_I2C_BUS_TIMEOUT_MS)) return ESP_ERR_TIMEOUT;
  portENTER_CRITICAL(&bus_mux);
  bus.request_callback = request_callback;
  bus.receive_callback = receive_callback;
  bus.arg = arg;
  portEXIT_CRITICAL(&bus_mux);
  xSemaphoreGive(bus.lock);
  return ESP_OK;
}

esp_err_t c3local_i2cSlaveInit(uint8_t num, int sda, int scl, uint16_t slaveID,
                              uint32_t frequency, size_t rx_len, size_t tx_len) {
  if (num != 0 || slaveID > 0x7f || sda == scl || sda < 0 || scl < 0 ||
      !GPIO_IS_VALID_OUTPUT_GPIO(sda) || !GPIO_IS_VALID_OUTPUT_GPIO(scl) ||
      rx_len == 0 || tx_len == 0) {
    return ESP_ERR_INVALID_ARG;
  }
  if (!take_lock(C3LOCAL_I2C_BUS_TIMEOUT_MS)) return ESP_ERR_TIMEOUT;
  if (bus.sda >= 0 || bus.events != NULL || bus.timer != NULL || bus.interrupt != NULL) {
    xSemaphoreGive(bus.lock);
    return ESP_ERR_INVALID_STATE;
  }

  esp_err_t err = ESP_FAIL;
  perimanSetBusDeinit(ESP32_BUS_TYPE_I2C_SLAVE_SDA, detach_bus);
  perimanSetBusDeinit(ESP32_BUS_TYPE_I2C_SLAVE_SCL, detach_bus);
  if (!perimanClearPinBus(sda) || !perimanClearPinBus(scl)) goto fail;

  // A slave never attempts bus clear by driving a line. Wait with both pads
  // configured as inputs while the master or another device owns the bus.
  const gpio_config_t pins = {
    .pin_bit_mask = (1ULL << sda) | (1ULL << scl),
    .mode = GPIO_MODE_INPUT,
    .pull_up_en = GPIO_PULLUP_ENABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE,
  };
  err = gpio_config(&pins);
  if (err != ESP_OK) goto fail;
  bus.sda = sda;
  bus.scl = scl;

  bus.rx = xRingbufferCreate(rx_len, RINGBUF_TYPE_BYTEBUF);
  bus.tx = malloc(tx_len);
  bus.rx_scratch = malloc(rx_len);
  bus.events = xQueueCreate(I2C_EVENT_QUEUE_LEN, sizeof(i2c_event_t));
  bus.rx_capacity = rx_len;
  bus.tx_capacity = tx_len;
  if (bus.rx == NULL || bus.rx_scratch == NULL || bus.tx == NULL || bus.events == NULL) {
    err = ESP_ERR_NO_MEM;
    goto fail;
  }

  // Configure the disconnected I2C peripheral before any bus pin can drive.
  periph_ll_enable_clk_clear_rst(PERIPH_I2C0_MODULE);
  bus.dev->int_ena.val = 0;
  bus.dev->int_clr.val = I2C_INTERRUPT_MASK;
  i2c_ll_set_mode(bus.dev, I2C_BUS_MODE_SLAVE);
  i2c_ll_enable_pins_open_drain(bus.dev, true);
  i2c_ll_enable_fifo_mode(bus.dev, true);
  i2c_ll_set_slave_addr(bus.dev, slaveID, false);
  if (frequency == 0) frequency = 100000;
  if (frequency > 880000) frequency = 880000;
  frequency = frequency * 5 / 4;
  i2c_hal_clk_config_t timing;
  i2c_ll_master_cal_bus_clk(40000000, frequency, &timing);
  i2c_ll_set_source_clk(bus.dev, SOC_MOD_CLK_XTAL);
  i2c_ll_master_set_bus_timing(bus.dev, &timing);
  const uint32_t threshold = frequency / 50000 + 2;
  i2c_ll_set_txfifo_empty_thr(bus.dev, threshold);
  i2c_ll_set_rxfifo_full_thr(bus.dev, SOC_I2C_FIFO_LEN - threshold);
  i2c_ll_set_sda_timing(bus.dev, 10, 10);
  i2c_ll_master_set_filter(bus.dev, 3);
  i2c_ll_set_tout(bus.dev, I2C_HARDWARE_TIMEOUT_EXPONENT);
  bus.dev->timeout.time_out_en = 1;
  bus.dev->scl_st_time_out.scl_st_to = I2C_HARDWARE_TIMEOUT_EXPONENT;
  bus.dev->scl_main_st_time_out.scl_main_st_to = I2C_HARDWARE_TIMEOUT_EXPONENT;

  err = esp_intr_alloc(ETS_I2C_EXT0_INTR_SOURCE, ESP_INTR_FLAG_LEVEL1, slave_isr, NULL, &bus.interrupt);
  if (err != ESP_OK) goto fail;
  err = start_watchdog();
  if (err != ESP_OK) goto fail;

  bus.owns_sda = perimanSetPinBus(sda, ESP32_BUS_TYPE_I2C_SLAVE_SDA, (void *)1, 0, -1);
  bus.owns_scl = perimanSetPinBus(scl, ESP32_BUS_TYPE_I2C_SLAVE_SCL, (void *)1, 0, -1);
  if (!bus.owns_sda || !bus.owns_scl) {
    err = ESP_FAIL;
    goto fail;
  }

  const int64_t deadline = esp_timer_get_time() + I2C_TIMEOUT_US;
  for (;;) {
    if (gpio_get_level(scl) && gpio_get_level(sda)) {
      esp_rom_delay_us(5);
      if (gpio_get_level(scl) && gpio_get_level(sda)) break;
    }
    if (esp_timer_get_time() >= deadline) {
      err = ESP_ERR_TIMEOUT;
      goto fail;
    }
    vTaskDelay(1);
  }

  // GPIO_MODE_INPUT does not guarantee the pad driver bit is open drain in
  // gpio_config(). Set the actual pad driver before enabling output.
  gpio_ll_od_enable(&GPIO, sda);
  gpio_ll_od_enable(&GPIO, scl);
  if (xTaskCreate(slave_task, "i2c_slave_task", 4096, NULL, 20, &bus.worker) != pdPASS) {
    err = ESP_ERR_NO_MEM;
    goto fail;
  }

  portENTER_CRITICAL(&bus_mux);
  if (gpio_ll_get_level(&GPIO, sda) && gpio_ll_get_level(&GPIO, scl)) {
    connect_bus();
  } else {
    // Activity started between the idle check and worker creation. Let the
    // same idle qualification used after an abort handle the attachment.
    bus.idle_since = -1;
    bus.recovering = true;
  }
  portEXIT_CRITICAL(&bus_mux);
  xSemaphoreGive(bus.lock);
  return ESP_OK;

fail:
  {
    const esp_err_t cleanup = free_resources();
    xSemaphoreGive(bus.lock);
    return cleanup == ESP_OK ? err : cleanup;
  }
}

esp_err_t c3local_i2cSlaveDeinit(uint8_t num) {
  if (num != 0) return ESP_ERR_INVALID_ARG;
  if (!take_lock(C3LOCAL_I2C_BUS_TIMEOUT_MS)) return ESP_ERR_TIMEOUT;

  if (bus.worker != NULL && !bus.stopping) {
    portENTER_CRITICAL(&bus_mux);
    release_outputs();
    bus.dev->int_ena.val = 0;
    bus.dev->int_clr.val = I2C_INTERRUPT_MASK;
    bus.recovering = false;
    bus.read_pending = false;
    bus.stopping = true;
    portEXIT_CRITICAL(&bus_mux);
    const i2c_event_t wake = {.kind = I2C_EVENT_WAKE};
    xQueueSend(bus.events, &wake, 0);
  }

  const int64_t deadline = esp_timer_get_time() + I2C_TIMEOUT_US;
  while (bus.worker != NULL && !bus.worker_quiescent &&
         bus.worker != xTaskGetCurrentTaskHandle() && esp_timer_get_time() < deadline) {
    vTaskDelay(1);
  }
  esp_err_t err = ESP_ERR_TIMEOUT;
  if (bus.worker == NULL || bus.worker_quiescent) {
    err = free_resources();
  }
  xSemaphoreGive(bus.lock);
  return err;
}

size_t c3local_i2cSlaveWrite(uint8_t num, const uint8_t *buf, uint32_t len, uint32_t timeout_ms) {
  if (num != 0 || buf == NULL || len == 0) return 0;
  if (timeout_ms > C3LOCAL_I2C_BUS_TIMEOUT_MS) timeout_ms = C3LOCAL_I2C_BUS_TIMEOUT_MS;
  // Zero requests a try-lock. It still permits a bounded copy if the lock is free.
  const uint32_t copy_budget_ms = timeout_ms == 0 ? C3LOCAL_I2C_BUS_TIMEOUT_MS : timeout_ms;
  const int64_t deadline = esp_timer_get_time() + (int64_t)copy_budget_ms * 1000;
  if (!take_lock(timeout_ms)) return 0;
  if (esp_timer_get_time() >= deadline) {
    xSemaphoreGive(bus.lock);
    return 0;
  }

  portENTER_CRITICAL(&bus_mux);
  const uint32_t generation = bus.generation;
  const bool from_worker = xTaskGetCurrentTaskHandle() == bus.worker;
  if (!bus.connected || (from_worker && (!bus.read_pending || bus.callback_generation != generation))) {
    portEXIT_CRITICAL(&bus_mux);
    xSemaphoreGive(bus.lock);
    return 0;
  }
  if (bus.read_pending && esp_timer_get_time() - bus.read_since >= I2C_TIMEOUT_US) {
    abort_transfer(C3LOCAL_I2C_TIMEOUT_REQUEST);
    portEXIT_CRITICAL(&bus_mux);
    xSemaphoreGive(bus.lock);
    return 0;
  }
  ++diag.tx_calls;
  diag.last_tx_requested = len;
  uint32_t prefix = 0;
  memcpy(&prefix, buf, len < sizeof(prefix) ? len : sizeof(prefix));
  diag.last_tx_prefix = prefix;
  uint32_t space;
  i2c_ll_get_txfifo_len(bus.dev, &space);
  diag.last_tx_free_before = space;
  const uint32_t in_fifo = len < space ? len : space;
  if (in_fifo != 0) {
    i2c_ll_write_txfifo(bus.dev, buf, in_fifo);
    if (bus.read_pending) bus.tx_primed = true;
    bus.tx_next = 0;
    bus.tx_length = 0;
  }
  portEXIT_CRITICAL(&bus_mux);

  // Copy at most a FIFO-sized batch with interrupts masked. The timer can
  // release the pads between batches even with a large caller buffer.
  size_t written = in_fifo;
  if (in_fifo != 0) {
    const size_t remaining = len - in_fifo;
    const size_t to_buffer = remaining < bus.tx_capacity ? remaining : bus.tx_capacity;
    while (written - in_fifo < to_buffer && esp_timer_get_time() < deadline) {
      const size_t pending = to_buffer - (written - in_fifo);
      const size_t batch = pending < SOC_I2C_FIFO_LEN ? pending : SOC_I2C_FIFO_LEN;
      portENTER_CRITICAL(&bus_mux);
      const bool current = bus.connected && generation == bus.generation;
      if (current) {
        memcpy(bus.tx + bus.tx_length, buf + written, batch);
        bus.tx_length += batch;
      }
      portEXIT_CRITICAL(&bus_mux);
      if (!current) break;
      written += batch;
    }
  }

  portENTER_CRITICAL(&bus_mux);
  if (bus.connected && generation == bus.generation) {
    if (written > in_fifo) i2c_ll_slave_enable_tx_it(bus.dev);
    i2c_ll_get_txfifo_len(bus.dev, &space);
    diag.last_tx_free_after = space;
  } else {
    written = 0;
    diag.last_tx_free_after = 0;
  }
  diag.last_tx_written = written;
  portEXIT_CRITICAL(&bus_mux);
  xSemaphoreGive(bus.lock);
  return written;
}

bool c3local_i2cGetDiagnostics(uint8_t num, c3local_i2c_diagnostics_t *out) {
  if (num != 0 || out == NULL) return false;
  portENTER_CRITICAL(&bus_mux);
  const bool initialized = bus.connected || bus.recovering || bus.stopping;
  if (initialized) {
    *out = diag;
    out->hw_ctr = bus.dev->ctr.val;
    out->hw_status = bus.dev->sr.val;
    out->hw_fifo_state = bus.dev->fifo_st.val;
    out->hw_interrupt_raw = bus.dev->int_raw.val;
    out->hw_interrupt_enable = bus.dev->int_ena.val;
    out->hw_stretch = bus.dev->scl_stretch_conf.val;
    out->isolated = !bus.connected;
    out->scl_level = bus.scl >= 0 ? gpio_ll_get_level(&GPIO, bus.scl) : -1;
    out->sda_level = bus.sda >= 0 ? gpio_ll_get_level(&GPIO, bus.sda) : -1;
  }
  portEXIT_CRITICAL(&bus_mux);
  return initialized;
}
