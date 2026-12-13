#pragma once
#include <stdint.h>

// esp32-s3 parameters: master = m5stack atoms3r on the pc usb,
// robot = esp32-s3 n16r8 with the uart to the teensy and the imu

// mac of each atom: tools/install_udev.sh prints it (it is the usb serial number), or
// pio pkg exec -- esptool.py --port /dev/ttyACM0 read_mac
constexpr uint8_t MAC_MASTER[6] = { 0xB4, 0x3A, 0x45, 0xBC, 0x9D, 0xD0 };   // atoms3r
constexpr uint8_t MAC_ROBOT[6]  = { 0x44, 0x1B, 0xF6, 0xD3, 0x79, 0xC0 };   // esp32-s3 n16r8

constexpr uint8_t ESPNOW_CHANNEL = 1;   // both sides on the same channel, no encryption

// robot esp <-> teensy uart (cross TX/RX, common gnd)
constexpr int      UART_TX_PIN = 18;       // GPIO18 -> teensy pin 0 (RX1)
constexpr int      UART_RX_PIN = 17;       // GPIO17 <- teensy pin 1 (TX1)
constexpr uint32_t UART_BAUD   = 460800;   // same as config.h BASE_BAUD

// mpu9250 on the robot esp
constexpr int      IMU_SDA_PIN   = 8;
constexpr int      IMU_SCL_PIN   = 9;
constexpr uint32_t IMU_I2C_HZ    = 400000;
constexpr uint8_t  IMU_ADDR      = 0x68;   // mpu9250, AD0 low
constexpr uint8_t  MAG_ADDR      = 0x0C;   // ak8963, through the mpu bypass
constexpr uint32_t IMU_PERIOD_US = 10000;  // 100 Hz

// BOOT button pressed while running: accel offset + gyro bias calibration (robot still and level),
// the accel offset saved in nvs. the gyro bias is measured on every boot.
// not at power-up: BOOT held during reset enters the download mode
constexpr int      PIN_BUTTON    = 0;
