#include "sensors.h"

#include <Arduino.h>
#include <Wire.h>

#include "config.h"

// ICM-20948 registers (bank 0)
static constexpr uint8_t ICM_ADDR = 0x69;  // AD0 high; 0x68 if AD0 low
static constexpr uint8_t REG_WHO_AM_I = 0x00;
static constexpr uint8_t REG_PWR_MGMT_1 = 0x06;
static constexpr uint8_t REG_GYRO_CONFIG_1 = 0x11;
static constexpr uint8_t REG_ACCEL_CONFIG_1 = 0x14;
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x2D;
static constexpr uint8_t REG_GYRO_XOUT_H = 0x33;

// +/-500 dps -> 65.5 LSB/(dps); +/-4 g -> 8192 LSB/g.
static constexpr float GYRO_LSB_PER_DPS = 65.5f;
static constexpr float ACCEL_LSB_PER_G = 8192.0f;

static bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool readBytes(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ICM_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; ++i) buf[i] = Wire.read();
  return true;
}

static int16_t be16(const uint8_t* p) {
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

bool imuInit() {
  Wire.begin();
  Wire.setClock(400000);
  uint8_t who = 0;
  if (!readBytes(REG_WHO_AM_I, &who, 1)) return false;
  if (who != 0xEA) return false;
  if (!writeReg(REG_PWR_MGMT_1, 0x01)) return false;      // wake, auto clock
  delay(10);
  if (!writeReg(REG_GYRO_CONFIG_1, 0x03)) return false;   // +/-500 dps, DLPF on
  if (!writeReg(REG_ACCEL_CONFIG_1, 0x03)) return false;  // +/-4 g, DLPF on
  return true;
}

bool imuRead(ImuSample& out) {
  uint8_t a[6], g[6];
  if (!readBytes(REG_ACCEL_XOUT_H, a, 6)) return false;
  if (!readBytes(REG_GYRO_XOUT_H, g, 6)) return false;
  const float ax = be16(a) / ACCEL_LSB_PER_G;
  const float ay = be16(a + 2) / ACCEL_LSB_PER_G;
  const float az = be16(a + 4) / ACCEL_LSB_PER_G;
  const float gx = be16(g) / GYRO_LSB_PER_DPS;
  const float gy = be16(g + 2) / GYRO_LSB_PER_DPS;
  const float gz = be16(g + 4) / GYRO_LSB_PER_DPS;
  out.accel_g[0] = ax * cfg::ACCEL_SIGN[0];
  out.accel_g[1] = ay * cfg::ACCEL_SIGN[1];
  out.accel_g[2] = az * cfg::ACCEL_SIGN[2];
  out.gyro_dps[0] = gx * cfg::GYRO_SIGN[0];
  out.gyro_dps[1] = gy * cfg::GYRO_SIGN[1];
  out.gyro_dps[2] = gz * cfg::GYRO_SIGN[2];
  out.timestamp_ms = millis();
  return true;
}

static float readChannel(uint8_t pin) {
  const unsigned long us = pulseIn(pin, HIGH, 25000UL);  // 25 ms timeout
  if (us == 0) return -1.0f;
  // Map 1000..2000 us to -1..1 (1500 us = centre).
  float v = (static_cast<float>(us) - 1500.0f) / 500.0f;
  if (v < -1.0f) v = -1.0f;
  if (v > 1.0f) v = 1.0f;
  return v;
}

RcInput rcRead() {
  RcInput rc{};
  // NOTE: PWM pulseIn is for bench testing. For flight, replace with an SBUS
  // parser on Serial2 (100 kbaud, inverted) and set rc.ok from the frame flag.
  static uint32_t last_ms = 0;
  const uint32_t now = millis();
  if (now - last_ms < 20) return rc;  // 50 Hz max
  last_ms = now;
  const float r = readChannel(cfg::PIN_RC_ROLL);
  const float p = readChannel(cfg::PIN_RC_PITCH);
  const float t = readChannel(cfg::PIN_RC_THR);
  const float y = readChannel(cfg::PIN_RC_YAW);
  rc.ok = (r >= 0.0f && p >= 0.0f && t >= 0.0f && y >= 0.0f);
  if (rc.ok) {
    rc.roll = r;
    rc.pitch = p;
    rc.throttle = (t + 1.0f) * 0.5f;
    rc.yaw = y;
  }
  return rc;
}

bool envRead(float& temp_c, float& humidity_pct, float& pressure_hpa, float& co2_ppm) {
  // TODO: SCD40 (CO2), BME680 (temp/humidity/pressure), PMS5003 (PM), MQ-135 (ADC).
  temp_c = 27.0f;
  humidity_pct = 50.0f;
  pressure_hpa = 1011.0f;
  co2_ppm = 455.0f;
  return false;  // false = values are placeholders, not real readings
}
