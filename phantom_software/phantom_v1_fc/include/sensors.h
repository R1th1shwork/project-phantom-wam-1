// Sensor access for Phantom V-1: ICM-20948 IMU (I2C), RC PWM inputs.
// GPS (M10), SCD40 CO2, BME680, PMS5003, MQ-135 hooks are declared here and
// marked TODO where the driver is not written yet.
#pragma once
#include <stdint.h>

struct ImuSample {
  float gyro_dps[3];   // x, y, z in deg/s
  float accel_g[3];    // x, y, z in g
  uint32_t timestamp_ms;
};

struct RcInput {
  float roll;      // -1..1
  float pitch;     // -1..1
  float throttle;  // 0..1
  float yaw;       // -1..1
  bool ok;         // true when pulses are valid
};

// Initialise ICM-20948. Returns false if WHO_AM_I is wrong.
bool imuInit();
// Read gyro + accel. Returns false on I2C error.
bool imuRead(ImuSample& out);
// Read PWM RC channels. ok=false if any pulse is missing.
RcInput rcRead();

// Placeholder data source for environmental telemetry (SCD40 / BME680 / PMS5003).
// Returns false until the real drivers are added.
bool envRead(float& temp_c, float& humidity_pct, float& pressure_hpa, float& co2_ppm);
