// board test: for each wheel, both ways, the firmware generates and counts the right steps.
// runs with the teensy on usb, so the robot is off (board design): it checks the step generation,
// not the motors (no encoders anyway)
#include <Arduino.h>
#include <arduino_freertos.h>
#include <FreeRTOS.h>
#include <task.h>
#include <math.h>
#include <unity.h>
#include "config.h"
#include "motors.h"

static const char *const NAMES[3] = { "F", "RL", "RR" };
static const float SPEED = 1.0f;          // wheel rad/s
static const uint32_t SPIN_MS = 2000;
static const float TOLERANCE = 0.02f;     // the steps come from a hardware timer: tight

static void stop() {
  const int32_t zero[3] = { 0, 0, 0 };
  motors_set_velocity(zero);
  motors_enable(false);
}

// steps counted vs commanded speed · time, over the real isr timing
static void spin(const int32_t v[3], uint32_t ms, int32_t got[3], float expected[3]) {
  int32_t c0[3], c1[3];
  steps_read(c0);
  uint32_t t0 = micros();
  motors_enable(true);
  motors_set_velocity(v);
  vTaskDelay(pdMS_TO_TICKS(ms));
  steps_read(c1);
  uint32_t t1 = micros();
  stop();
  for (uint8_t i = 0; i < 3; i++) {
    int32_t clamped = v[i] > motors::WHEEL_VMAX ? motors::WHEEL_VMAX : v[i] < -motors::WHEEL_VMAX ? -motors::WHEEL_VMAX : v[i];
    float rad_s = clamped / 1000.0f;
    expected[i] = rad_s * (t1 - t0) * 1e-6f / (2 * PI) * motors::STEPS_PER_WHEEL_REV;
    got[i] = c1[i] - c0[i];
  }
}

static void check_wheel(uint8_t w, float rad_s) {
  char msg[160];
  snprintf(msg, sizeof(msg), "MIRA: la rueda %s debe girar %s (%+.1f rad/s, %.1f s)", NAMES[w],
           rad_s > 0 ? "en positivo" : "en negativo", rad_s, SPIN_MS / 1000.0f);
  TEST_MESSAGE(msg);
  int32_t v[3] = { 0, 0, 0 };
  v[w] = lroundf(rad_s * 1000);
  int32_t got[3];
  float expected[3];
  spin(v, SPIN_MS, got, expected);

  snprintf(msg, sizeof(msg), "%s %+.1f rad/s: no se generan pasos (IntervalTimer)", NAMES[w], rad_s);
  TEST_ASSERT_NOT_EQUAL_MESSAGE(0, got[w], msg);
  snprintf(msg, sizeof(msg), "%s %+.1f rad/s: pasos con el signo al revés", NAMES[w], rad_s);
  TEST_ASSERT_TRUE_MESSAGE((got[w] > 0) == (expected[w] > 0), msg);
  snprintf(msg, sizeof(msg), "%s %+.1f rad/s: pasos esperados %+.0f, contados %+ld (la cpu no llega a tiempo)",
           NAMES[w], rad_s, expected[w], (long)got[w]);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOLERANCE * fabsf(expected[w]), expected[w], (float)got[w], msg);
  for (uint8_t i = 0; i < 3; i++) {
    if (i == w) continue;
    snprintf(msg, sizeof(msg), "%s: también ha dado pasos %s (%+ld)", NAMES[w], NAMES[i], (long)got[i]);
    TEST_ASSERT_EQUAL_INT32_MESSAGE(0, got[i], msg);
  }
}

void test_F_positivo()  { check_wheel(0, +SPEED); }
void test_F_negativo()  { check_wheel(0, -SPEED); }
void test_RL_positivo() { check_wheel(1, +SPEED); }
void test_RL_negativo() { check_wheel(1, -SPEED); }
void test_RR_positivo() { check_wheel(2, +SPEED); }
void test_RR_negativo() { check_wheel(2, -SPEED); }

// the 3 wheels at WHEEL_VMAX at once: the isrs keep up (most interrupts per second).
// a wheel that buzzes without turning here has too little current or too much speed
void test_tres_ruedas_a_vmax() {
  TEST_MESSAGE("MIRA: las 3 ruedas a velocidad máxima, sin zumbar ni saltar pasos");
  const int32_t v[3] = { motors::WHEEL_VMAX, -motors::WHEEL_VMAX, motors::WHEEL_VMAX };
  int32_t got[3];
  float expected[3];
  spin(v, SPIN_MS, got, expected);
  for (uint8_t i = 0; i < 3; i++) {
    char msg[128];
    snprintf(msg, sizeof(msg), "%s a WHEEL_VMAX: pasos esperados %+.0f, contados %+ld (isr saturada)",
             NAMES[i], expected[i], (long)got[i]);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOLERANCE * fabsf(expected[i]), expected[i], (float)got[i], msg);
  }
}

// CMD_VEL above WHEEL_VMAX is clamped, not obeyed
void test_saturacion() {
  const int32_t v[3] = { 10 * motors::WHEEL_VMAX, 0, 0 };
  int32_t got[3];
  float expected[3];
  spin(v, 500, got, expected);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOLERANCE * expected[0], expected[0], (float)got[0], "no satura a WHEEL_VMAX");
}

void test_reset_pasos() {
  const int32_t v[3] = { 1000, 1000, 1000 };
  int32_t got[3];
  float expected[3];
  spin(v, 200, got, expected);
  steps_reset();
  int32_t c[3];
  steps_read(c);
  const int32_t zeros[3] = { 0, 0, 0 };
  TEST_ASSERT_EQUAL_INT32_ARRAY(zeros, c, 3);
}

void setUp() { vTaskDelay(pdMS_TO_TICKS(500)); }   // let the previous wheel settle, time to watch
void tearDown() { stop(); }

static void run_tests(void *) {
  UNITY_BEGIN();
  RUN_TEST(test_F_positivo);
  RUN_TEST(test_F_negativo);
  RUN_TEST(test_RL_positivo);
  RUN_TEST(test_RL_negativo);
  RUN_TEST(test_RR_positivo);
  RUN_TEST(test_RR_negativo);
  RUN_TEST(test_tres_ruedas_a_vmax);
  RUN_TEST(test_saturacion);
  RUN_TEST(test_reset_pasos);
  UNITY_END();
  vTaskDelete(nullptr);
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 10000) {}   // wait for pio test to open the port
  motors_begin();
  xTaskCreate(run_tests, "tests", 4096, nullptr, 2, nullptr);
  vTaskStartScheduler();
}

void loop() {}
