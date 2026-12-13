#include <Arduino.h>
#include "protocol.h"
#include "motors.h"
#include "config.h"
#include <arduino_freertos.h>
#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>

bool     enabled = false;
uint8_t  last_ctrl = 0;
uint32_t last_cmd_ms = 0;
SemaphoreHandle_t state_mutex;
StaticSemaphore_t state_mutex_storage;
uint32_t last_enc_us = 0;
bool watchdog_active = false;
void comms_task(void *);
TaskHandle_t status_handle;
static uint8_t rx_extra[256];   // BASE_PORT rx buffer is 64 B: room for bursts from the esp

void request_status() {
  xTaskNotifyGive(status_handle);
}

void send_status() {
  StatusMsg m;
  xSemaphoreTake(state_mutex, portMAX_DELAY);
  m.fw_version = FW_VERSION;
  m.state = enabled | (millis() - last_cmd_ms > WATCHDOG_MS) << 1;
  m.last_ctrl = last_ctrl;
  m.rx_bad = rx_bad;
  m.rx_bytes = rx_bytes;
  m.uptime_ms = millis();
  send_msg(MSG_STATUS, &m, sizeof(m));
  xSemaphoreGive(state_mutex);
}

// the step counters at this instant
void send_enc() {
  EncMsg m;
  noInterrupts();
  m.ts_us = micros();
  steps_read(m.cnt);
  interrupts();
  xSemaphoreTake(state_mutex, portMAX_DELAY);
  send_msg(MSG_ENC, &m, sizeof(m));
  xSemaphoreGive(state_mutex);
}

void watchdog_task(void *) {
  for (;;) {
    bool expired;
    xSemaphoreTake(state_mutex, portMAX_DELAY);
    expired = millis() - last_cmd_ms > WATCHDOG_MS;
    if (!enabled || expired) {
      const int32_t stop[3] = { 0, 0, 0 };
      motors_set_velocity(stop);
    }
    bool notify = expired != watchdog_active;   // STATUS when it trips and when it recovers
    watchdog_active = expired;
    xSemaphoreGive(state_mutex);

    if (notify) request_status();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void status_task(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(STATUS_PERIOD_MS));   // periodic or on request
    send_status();
  }
}

void setup() {
  BASE_PORT.begin(BASE_BAUD);
  BASE_PORT.addMemoryForRead(rx_extra, sizeof(rx_extra));
  motors_begin();
  BASE_PORT.write((uint8_t)0x00);   // lone delimiter so the other side can sync
  state_mutex = xSemaphoreCreateMutexStatic(&state_mutex_storage);
  xTaskCreate(comms_task, "comms", 1024, nullptr, 3, nullptr);
  xTaskCreate(watchdog_task, "watchdog", 1024, nullptr, 2, nullptr);
  xTaskCreate(status_task, "status", 1024, nullptr, 2, &status_handle);
  vTaskStartScheduler();   // never returns
}

void loop() {}   // unused with freertos

void comms_task(void *) {
  last_enc_us = micros();
  for (;;) {
    uint8_t type, len, payload[60];
    while (read_msg(type, payload, len)) {
      if (type == MSG_CMD_VEL) {
        if (len != sizeof(CmdVelMsg)) { rx_bad = rx_bad + 1; continue; }
        CmdVelMsg m;
        memcpy(&m, payload, sizeof(m));
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        if (!enabled) {
          xSemaphoreGive(state_mutex);
          continue;
        }
        motors_set_velocity(m.vel);
        last_cmd_ms = millis();
        xSemaphoreGive(state_mutex);
      } else if (type == MSG_CTRL) {
        if (len != sizeof(CtrlMsg)) { rx_bad = rx_bad + 1; continue; }
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        last_ctrl = payload[0];
        if (last_ctrl == CTRL_ENABLE) {
          enabled = true;
        } else if (last_ctrl == CTRL_DISABLE) {
          enabled = false;
        } else if (last_ctrl == CTRL_RESET_ENCODERS) {
          steps_reset();
        }
        motors_enable(enabled);
        xSemaphoreGive(state_mutex);
        request_status();
      }
    }

    if (micros() - last_enc_us >= ENC_PERIOD_US) {
      send_enc();
      last_enc_us += ENC_PERIOD_US;   // fixed period, no drift
    }
    vTaskDelay(1);
  }
}
