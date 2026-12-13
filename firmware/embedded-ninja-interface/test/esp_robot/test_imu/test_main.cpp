// board test on the robot esp (esp32-s3 n16r8): the mpu9250 + ak8963 answer and give sane data.
// robot still and level, as mounted. uses the factory calibration only (does not touch the nvs)
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>
#include <unity.h>
#include "IMUMPU9250.h"
#include "link_config.h"

static IMUMPU9250 imu(IMU_ADDR, MAG_ADDR);
static char msg[160];
static uint8_t who = 0;   // 0x71 MPU9250, 0x73 MPU9255, 0x70 MPU6500 (no magnetometer)

struct Stats {   // mean and standard deviation per axis
  measure mean, sd;
};

static Stats sample_accel_gyro(int n, bool gyro) {
  double s[3] = { 0, 0, 0 }, s2[3] = { 0, 0, 0 };
  int ok = 0;
  for (int i = 0; i < n; i++) {
    measure a, g;
    if (imu.getAccelGyro(a, g)) {
      measure &m = gyro ? g : a;
      float v[3] = { m.x, m.y, m.z };
      for (int k = 0; k < 3; k++) { s[k] += v[k]; s2[k] += v[k] * v[k]; }
      ok++;
    }
    delay(10);
  }
  TEST_ASSERT_EQUAL_MESSAGE(n, ok, "lecturas fallidas por I2C durante el muestreo");
  float mean[3], sd[3];
  for (int k = 0; k < 3; k++) {
    mean[k] = s[k] / ok;
    sd[k] = sqrt(fmax(0.0, s2[k] / ok - mean[k] * mean[k]));
  }
  return { { mean[0], mean[1], mean[2] }, { sd[0], sd[1], sd[2] } };
}

// first, who is on the bus at all: tells wiring problems from a wrong address or chip
void test_escaneo_i2c() {
  char found[96] = "";
  int n = 0;
  for (uint8_t addr = 0x08; addr < 0x78; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      snprintf(found + strlen(found), sizeof(found) - strlen(found), " 0x%02X", addr);
      n++;
    }
  }
  snprintf(msg, sizeof(msg), "dispositivos I2C en SDA=%d SCL=%d:%s", IMU_SDA_PIN, IMU_SCL_PIN, n ? found : " ninguno");
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE_MESSAGE(n > 0, "nada en el bus: SDA/SCL cambiados, sin alimentación o sin masa");
  bool at_69 = strstr(found, "0x69") != nullptr, at_68 = strstr(found, "0x68") != nullptr;
  TEST_ASSERT_FALSE_MESSAGE(at_69 && !at_68 && IMU_ADDR == 0x68, "la IMU está en 0x69 (AD0 en alto): IMU_ADDR = 0x69 en link_config.h");
  snprintf(msg, sizeof(msg), "no hay nada en 0x%02X (IMU_ADDR)", IMU_ADDR);
  TEST_ASSERT_TRUE_MESSAGE(strstr(found, IMU_ADDR == 0x68 ? "0x68" : "0x69") != nullptr, msg);
}

void test_mpu9250_who_am_i() {
  snprintf(msg, sizeof(msg), "MPU9250 no contesta en 0x%02X (SDA G%d, SCL G%d, alimentación, AD0)", IMU_ADDR,
           IMU_SDA_PIN, IMU_SCL_PIN);
  TEST_ASSERT_TRUE_MESSAGE(imu.read(IMU_ADDR, 0x75, 1, &who), msg);
  snprintf(msg, sizeof(msg), "WHO_AM_I = 0x%02X: no es de la familia MPU9250 (0x71 MPU9250, 0x73 MPU9255, 0x70 MPU6500)", who);
  TEST_ASSERT_TRUE_MESSAGE(who == 0x71 || who == 0x73 || who == 0x70, msg);
  if (who == 0x70) TEST_MESSAGE("es un MPU6500: acelerómetro y giroscopio, SIN magnetómetro");
  TEST_ASSERT_TRUE_MESSAGE(imu.begin(), "imu.begin() falla");
}

void test_ak8963_who_am_i() {
  if (who == 0x70) TEST_IGNORE_MESSAGE("MPU6500: no tiene AK8963");
  TEST_ASSERT_TRUE_MESSAGE(imu.beginMag(), "AK8963 no contesta (WHO_AM_I 0x48) en modo bypass: módulo sin magnetómetro");
}

// 1000 reads at 100 Hz without a single I2C error: wiring and pull-ups are fine
void test_bus_i2c_estable() {
  int fails = 0;
  for (int i = 0; i < 1000; i++) {
    measure a, g;
    if (!imu.getAccelGyro(a, g)) fails++;
    delay(1);
  }
  snprintf(msg, sizeof(msg), "%d de 1000 lecturas fallidas: cable largo, pull-ups o IMU_I2C_HZ demasiado alto", fails);
  TEST_ASSERT_EQUAL_MESSAGE(0, fails, msg);
}

void test_acelerometro() {
  Stats a = sample_accel_gyro(200, false);
  float norm = sqrt(a.mean.x * a.mean.x + a.mean.y * a.mean.y + a.mean.z * a.mean.z);
  snprintf(msg, sizeof(msg), "|a| = %.3f g en reposo (debe ser ~1): escala o sensor dañado (a = %.2f %.2f %.2f)",
           norm, a.mean.x, a.mean.y, a.mean.z);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.1f, 1.0f, norm, msg);
  snprintf(msg, sizeof(msg), "la gravedad no cae en z (a = %.2f %.2f %.2f g): IMU no montada plana o robot inclinado",
           a.mean.x, a.mean.y, a.mean.z);
  TEST_ASSERT_TRUE_MESSAGE(fabsf(a.mean.z) > 0.95f, msg);
  snprintf(msg, sizeof(msg), "ruido del acelerómetro %.3f %.3f %.3f g: vibración o filtro paso bajo", a.sd.x, a.sd.y, a.sd.z);
  TEST_ASSERT_TRUE_MESSAGE(a.sd.x < 0.02f && a.sd.y < 0.02f && a.sd.z < 0.02f, msg);
}

void test_giroscopio() {
  Stats g = sample_accel_gyro(200, true);   // no bias removed yet: raw zero-rate offset
  snprintf(msg, sizeof(msg), "bias del giroscopio %.1f %.1f %.1f °/s: fuera de lo normal (< 10) o el robot se mueve",
           g.mean.x, g.mean.y, g.mean.z);
  TEST_ASSERT_TRUE_MESSAGE(fabsf(g.mean.x) < 10 && fabsf(g.mean.y) < 10 && fabsf(g.mean.z) < 10, msg);
  snprintf(msg, sizeof(msg), "ruido del giroscopio %.2f %.2f %.2f °/s: vibración (¿motores en marcha?)", g.sd.x, g.sd.y, g.sd.z);
  TEST_ASSERT_TRUE_MESSAGE(g.sd.x < 0.5f && g.sd.y < 0.5f && g.sd.z < 0.5f, msg);
  imu.calibrate(false);
  g = sample_accel_gyro(100, true);
  snprintf(msg, sizeof(msg), "después de calibrar queda %.2f %.2f %.2f °/s: la calibración no quita el bias",
           g.mean.x, g.mean.y, g.mean.z);
  TEST_ASSERT_TRUE_MESSAGE(fabsf(g.mean.x) < 0.3f && fabsf(g.mean.y) < 0.3f && fabsf(g.mean.z) < 0.3f, msg);
}

void test_magnetometro() {
  if (who == 0x70) TEST_IGNORE_MESSAGE("MPU6500: no tiene magnetómetro");
  // continuous mode at 100 Hz: a new sample every 10 ms
  int fresh = 0;
  measure m, first = { 0, 0, 0 };
  bool varies = false;
  double sum[3] = { 0, 0, 0 };
  for (int i = 0; i < 100; i++) {
    if (imu.getMag(m)) {
      if (fresh == 0) first = m;
      varies |= m.x != first.x || m.y != first.y || m.z != first.z;
      sum[0] += m.x; sum[1] += m.y; sum[2] += m.z;
      fresh++;
    }
    delay(12);
  }
  snprintf(msg, sizeof(msg), "solo %d muestras nuevas de 100 (modo continuo 100 Hz, saturación por imanes cerca)", fresh);
  TEST_ASSERT_TRUE_MESSAGE(fresh > 80, msg);
  TEST_ASSERT_TRUE_MESSAGE(varies, "el magnetómetro devuelve siempre lo mismo: bloqueado");
  float mx = sum[0] / fresh, my = sum[1] / fresh, mz = sum[2] / fresh;
  float norm = sqrt(mx * mx + my * my + mz * mz);
  // earth 25-65 uT; without hard iron calibration the robot adds its own field (steppers, screws)
  snprintf(msg, sizeof(msg), "|B| = %.0f uT (m = %.0f %.0f %.0f): la Tierra da 25-65, con el robot sin calibrar hasta ~300",
           norm, mx, my, mz);
  TEST_ASSERT_TRUE_MESSAGE(norm > 10 && norm < 300, msg);
}

void setUp() {}
void tearDown() {}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 10000) {}   // wait for pio test to open the usb port
  delay(500);
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN, IMU_I2C_HZ);
  UNITY_BEGIN();
  RUN_TEST(test_escaneo_i2c);
  RUN_TEST(test_mpu9250_who_am_i);
  RUN_TEST(test_ak8963_who_am_i);
  RUN_TEST(test_bus_i2c_estable);
  RUN_TEST(test_acelerometro);
  RUN_TEST(test_giroscopio);
  RUN_TEST(test_magnetometro);
  UNITY_END();
}

void loop() {}
