#pragma once
#include <Arduino.h>
#include "config.h"

// 3 omni wheels, order F, RL, RR
void motors_begin();
void motors_enable(bool on);
void motors_set(const bool dir[3], const float speed[3]);   // speed in motor rpm
// wheel mrad/s like CMD_VEL: below WHEEL_VMIN stops, clamps to WHEEL_VMAX, applies MOTOR_SIGN and GEAR_RATIO
void motors_set_velocity(const int32_t mrad_s[3]);

// open loop "encoders": microsteps sent to each motor, same sign as CMD_VEL
// (STEPS_PER_WHEEL_REV counts per wheel turn). lost steps are not seen
void steps_read(int32_t cnt[3]);
void steps_reset();
