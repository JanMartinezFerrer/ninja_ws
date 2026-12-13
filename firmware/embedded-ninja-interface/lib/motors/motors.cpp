#include "motors.h"
#include <IntervalTimer.h>

using namespace motors;

IntervalTimer motor_F;
IntervalTimer motor_RL;
IntervalTimer motor_RR;

volatile bool pulse_F  = LOW;
volatile bool pulse_RL = LOW;
volatile bool pulse_RR = LOW;

bool stop_F  = true;
bool stop_RL = true;
bool stop_RR = true;

float interval_F  = 0;
float interval_RL = 0;
float interval_RR = 0;

// step counts and the +1/-1 each step adds (current DIR with MOTOR_SIGN applied)
volatile int32_t step_count_F  = 0;
volatile int32_t step_count_RL = 0;
volatile int32_t step_count_RR = 0;
volatile int8_t  step_inc_F  = 0;
volatile int8_t  step_inc_RL = 0;
volatile int8_t  step_inc_RR = 0;

// each interrupt toggles STEP: 2 interrupts per step. the driver steps on the rising edge,
// that is where the step is counted
static inline void step_pulse(volatile bool &pulse, uint8_t pin, volatile int32_t &count, int8_t inc) {
  pulse = !pulse;
  digitalWriteFast(pin, pulse);
  if (pulse) count += inc;
}
void set_pulse_F()  { step_pulse(pulse_F,  PIN_STEP_F,  step_count_F,  step_inc_F); }
void set_pulse_RL() { step_pulse(pulse_RL, PIN_STEP_RL, step_count_RL, step_inc_RL); }
void set_pulse_RR() { step_pulse(pulse_RR, PIN_STEP_RR, step_count_RR, step_inc_RR); }

// interrupt interval = half a step period
float get_interval(float rpm) {
  return 1000000.0f * 60.0f / (rpm * MOTOR_STEPS * MSTP) / 2.0f;
}

void set_speed(IntervalTimer &timer, void (*isr)(), bool &stopped, float &interval, float rpm) {
  if (rpm != 0) {
    interval = get_interval(rpm);
    if (stopped) {
      timer.begin(isr, interval);
      stopped = false;
    } else {
      timer.update(interval);       // already running: just change the period
    }
  } else {
    timer.end();
    stopped = true;
  }
}

// DIR pin and step increment change together, so the isr never counts with a stale sign
static void set_dir(uint8_t pin, volatile int8_t &inc, bool dir, uint8_t i) {
  noInterrupts();
  digitalWriteFast(pin, dir);
  inc = dir ? MOTOR_SIGN[i] : -MOTOR_SIGN[i];
  interrupts();
}

void motors_begin() {
  pinMode(PIN_DIR_F,  OUTPUT);  pinMode(PIN_STEP_F,  OUTPUT);
  pinMode(PIN_DIR_RL, OUTPUT);  pinMode(PIN_STEP_RL, OUTPUT);
  pinMode(PIN_DIR_RR, OUTPUT);  pinMode(PIN_STEP_RR, OUTPUT);
  pinMode(PIN_EN, OUTPUT);

  set_dir(PIN_DIR_F,  step_inc_F,  HIGH, 0);
  set_dir(PIN_DIR_RL, step_inc_RL, HIGH, 1);
  set_dir(PIN_DIR_RR, step_inc_RR, HIGH, 2);
  motors_enable(false);           // the protocol starts with motors disabled

  set_speed(motor_F,  set_pulse_F,  stop_F,  interval_F,  0);
  set_speed(motor_RL, set_pulse_RL, stop_RL, interval_RL, 0);
  set_speed(motor_RR, set_pulse_RR, stop_RR, interval_RR, 0);
}

void motors_enable(bool on) {
  digitalWrite(PIN_EN, on ? LOW : HIGH);
}

void motors_set(const bool dir[3], const float speed[3]) {
  set_dir(PIN_DIR_F,  step_inc_F,  dir[0], 0);
  set_dir(PIN_DIR_RL, step_inc_RL, dir[1], 1);
  set_dir(PIN_DIR_RR, step_inc_RR, dir[2], 2);
  set_speed(motor_F,  set_pulse_F,  stop_F,  interval_F,  speed[0]);
  set_speed(motor_RL, set_pulse_RL, stop_RL, interval_RL, speed[1]);
  set_speed(motor_RR, set_pulse_RR, stop_RR, interval_RR, speed[2]);
}

static float to_rpm(int32_t mrad_s) {
  const int32_t v = abs(mrad_s);
  if (v < WHEEL_VMIN) return 0;
  return min(v, WHEEL_VMAX) / 1000.0f * 60.0f / (2.0f * PI) * GEAR_RATIO;
}

static bool dir(const int32_t v[3], uint8_t i) {
  return v[i] * MOTOR_SIGN[i] >= 0;
}

void motors_set_velocity(const int32_t mrad_s[3]) {
  bool directions[3];
  float speeds[3];
  for (uint8_t i = 0; i < 3; i++) {
    directions[i] = dir(mrad_s, i);
    speeds[i] = to_rpm(mrad_s[i]);
  }
  motors_set(directions, speeds);
}

// the 3 counters in one critical section: a single sampling instant
void steps_read(int32_t cnt[3]) {
  noInterrupts();
  cnt[0] = step_count_F;
  cnt[1] = step_count_RL;
  cnt[2] = step_count_RR;
  interrupts();
}

void steps_reset() {
  noInterrupts();
  step_count_F  = 0;
  step_count_RL = 0;
  step_count_RR = 0;
  interrupts();
}
