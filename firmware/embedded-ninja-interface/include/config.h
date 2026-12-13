#pragma once
#include <stdint.h>

// base (teensy) parameters. wheel order everywhere: F, RL, RR (front, rear left, rear right)
#define FW_VERSION 1   // bump when the protocol changes; the pc checks it

namespace motors {
  // stepper drivers: STEP/DIR per motor (tmc2209 standalone, no uart)
  // found with env:teensy40_pins (2/3 is another actuator, unused here)
  constexpr uint8_t PIN_DIR_F   = 6;
  constexpr uint8_t PIN_STEP_F  = 7;
  constexpr uint8_t PIN_DIR_RL  = 8;
  constexpr uint8_t PIN_STEP_RL = 9;
  constexpr uint8_t PIN_DIR_RR  = 4;
  constexpr uint8_t PIN_STEP_RR = 5;
  constexpr uint8_t PIN_EN      = 21;   // EN shared by the drivers, low = enabled. if EN is tied to gnd it does nothing

  constexpr float   MOTOR_STEPS = 200.0f;   // full steps per motor turn (1.8°)
  constexpr float   MSTP        = 8.0f;     // microsteps: must match MS1/MS2 on the drivers (both low = 8)
  constexpr float   GEAR_RATIO  = 1.0f;     // motor turns per wheel turn: direct drive (checked: 1 rad/s = 1 turn in 6.3 s)
  constexpr int32_t WHEEL_VMAX  = 35000;    // max wheel speed in mrad/s; CMD_VEL is clamped here
  constexpr int32_t WHEEL_VMIN  = 100;      // below this (mrad/s) the wheel stops: a slower step period delays the next speed change

  // positive = the wheel turns positive about its own axle (pointing outward, right hand).
  // +1 if DIR high does that, -1 if that motor is wired the other way.
  // checked on the robot: DIR high turns all three clockwise seen from outside = negative
  constexpr int8_t MOTOR_SIGN[3] = { -1, -1, -1 };

  // ENC counts are microsteps sent, same sign as CMD_VEL
  constexpr float STEPS_PER_WHEEL_REV = MOTOR_STEPS * MSTP * GEAR_RATIO;   // 1600
}

// link with the robot esp32
#define BASE_PORT Serial1                  // LPUART6 (protocol.cpp clears its overrun), pins 0 (RX1) and 1 (TX1). Serial = usb, to test without the esps
constexpr uint32_t BASE_BAUD = 460800;     // same as link_config.h UART_BAUD

constexpr uint32_t ENC_PERIOD_US    = 10000;   // ENC frames at 100 Hz, always (also with motors disabled)
constexpr uint32_t WATCHDOG_MS      = 100;   // no CMD_VEL for this long -> stop
constexpr uint32_t STATUS_PERIOD_MS = 1000;
