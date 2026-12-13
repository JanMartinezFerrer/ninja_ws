// esp robot (esp32-s3 n16r8 on the base): teensy uart <-> esp-now, frames forwarded untouched,
// plus its own IMU frames at 100 Hz (gyro + accel, no filter: the ekf fuses them). debug on its own usb
#include <Arduino.h>
#include <Wire.h>
#include "IMUMPU9250.h"
#include "espnow_link.h"
#include "link_config.h"
#include "protocol.h"

#define TEENSY Serial1

static constexpr float G = 9.80665f;

static IMUMPU9250 imu(IMU_ADDR, MAG_ADDR);
static bool imu_ok = false;

// blocks a few seconds (the calibrations wait for the robot to be still): only at boot or
// when the imu comes back. meanwhile the teensy watchdog keeps the motors stopped.
// the magnetometer is not used (the mpu6500 has none)
static bool imu_start(bool full_calibration) {
  if (!imu.begin()) return false;
  if (full_calibration || !imu.loadCalibration()) {
    imu.calibrate(true);                         // gyro bias + accel offset, robot level
    imu.saveCalibration();
  } else {
    imu.calibrate(false);                        // gyro bias only
  }
  imu.printCalibration();
  return true;
}

// one sample in SI units. false = i2c error
static bool imu_step(ImuMsg &m) {
  measure a, g;   // g and °/s, calibration offsets already removed by the library
  if (!imu.getAccelGyro(a, g)) return false;
  m.gyro[0] = g.x * DEG_TO_RAD;
  m.gyro[1] = g.y * DEG_TO_RAD;
  m.gyro[2] = g.z * DEG_TO_RAD;
  m.acc[0] = a.x * G;
  m.acc[1] = a.y * G;
  m.acc[2] = a.z * G;
  return true;
}

// ---------- main ----------
static uint8_t imu_seq = 0;   // its own seq, separate from the teensy's
static uint32_t next_imu_us;
static uint32_t last_retry_ms = 0;

void setup() {
  Serial.begin(115200);   // usb, debug only
  Serial.setTxTimeoutMs(0);   // never block when no pc is listening
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  TEENSY.setRxBufferSize(1024);
  TEENSY.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN, IMU_I2C_HZ);
  imu_ok = imu_start(false);
  link_begin(MAC_MASTER, ESPNOW_CHANNEL);
  next_imu_us = micros();
}

void loop() {
  link_from_stream(TEENSY);   // teensy -> pc
  link_to_stream(TEENSY);     // pc -> teensy

  if (digitalRead(PIN_BUTTON) == LOW) {   // BOOT: accel + gyro calibration, saved in nvs (~3 s, link paused)
    Serial.println("IMU: full calibration requested (BOOT button)");
    imu_ok = imu_start(true);
    next_imu_us = micros();
    return;
  }

  if (!imu_ok) {   // no imu: retry once per second, no IMU frames meanwhile
    if (millis() - last_retry_ms > 1000) {
      last_retry_ms = millis();
      imu_ok = imu_start(false);
      next_imu_us = micros();
    }
    return;
  }
  if ((int32_t)(micros() - next_imu_us) >= 0) {
    next_imu_us += IMU_PERIOD_US;   // fixed period, no drift
    ImuMsg m;
    m.ts_us = micros();
    if (!imu_step(m)) {
      imu_ok = false;
      Serial.println("IMU: read failed, retrying");
      return;
    }
    uint8_t out[sizeof(ImuMsg) + 6];
    uint8_t n = encode_frame(MSG_IMU, imu_seq++, &m, sizeof(m), out);
    link_send(out, n);
  }
}
