// Phantom V-1 flight controller - Teensy 4.1
// Loop: IMU -> AHRS -> angle PID (outer) -> rate PID (inner) -> mixer -> PWM.
// Failsafe: RC loss / low battery / stale IMU -> throttle 0, surfaces neutral.
#include <Arduino.h>

#include "ahrs.h"
#include "config.h"
#include "failsafe.h"
#include "mixer.h"
#include "pid.h"
#include "sensors.h"
#include "telemetry.h"

static ComplementaryAHRS ahrs;
static PID rate_roll(cfg::RATE_KP_ROLL, cfg::RATE_KI_ROLL, cfg::RATE_KD_ROLL, -1, 1, -0.5f, 0.5f, 30.0f);
static PID rate_pitch(cfg::RATE_KP_PITCH, cfg::RATE_KI_PITCH, cfg::RATE_KD_PITCH, -1, 1, -0.5f, 0.5f, 30.0f);
static PID rate_yaw(cfg::RATE_KP_YAW, cfg::RATE_KI_YAW, cfg::RATE_KD_YAW, -1, 1, -0.5f, 0.5f, 20.0f);
static FailsafeMonitor failsafe(cfg::RC_TIMEOUT_MS, cfg::BATTERY_LOW_V, cfg::IMU_TIMEOUT_MS, cfg::FS_RECOVER_MS);

static ImuSample imu{};
static RcInput rc{};
static bool imu_ok = false;
static uint32_t last_imu_ms = 0;
static uint32_t last_rate_ms = 0;
static uint32_t last_angle_ms = 0;
static uint32_t last_telem_ms = 0;
static float rate_sp[3] = {0, 0, 0};   // roll, pitch, yaw rate setpoint (deg/s)
static float pid_out[3] = {0, 0, 0};   // roll, pitch, yaw (-1..1)
static float battery_v = 16.2f;        // TODO: read from PM ADC divider
static float alt_m = 0.0f;             // TODO: M10 GPS / VL53L0X
static int sats = 0;                   // TODO: M10 GPS
static float rssi_dbm = 0.0f;          // TODO: NRF24 link quality

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void writePwm(uint8_t pin, float value) {
  // Center 1500 us, +/-500 us at full deflection, scaled to 8-bit PWM (12-bit on Teensy -> use analogWrite).
  const float clamped = clampf(value, -1.0f, 1.0f);
  const int pwm = static_cast<int>((clamped * 0.5f + 0.5f) * 255.0f);
  analogWrite(pin, pwm);
}

static void applyOutputs(const MixerOutput& out, bool failsafe_active) {
  if (failsafe_active) {
    for (int i = 0; i < 4; ++i) {
      analogWrite(cfg::PIN_MOTOR[i], 0);
      writePwm(cfg::PIN_SERVO[i], 0.0f);
    }
    return;
  }
  for (int i = 0; i < 4; ++i) {
    analogWrite(cfg::PIN_MOTOR[i], static_cast<int>(clampf(out.motor[i], 0.0f, 1.0f) * 255.0f));
    writePwm(cfg::PIN_SERVO[i], clampf(out.servo[i] + cfg::SERVO_TRIM[i], -cfg::SERVO_LIMIT, cfg::SERVO_LIMIT));
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 4; ++i) {
    pinMode(cfg::PIN_MOTOR[i], OUTPUT);
    pinMode(cfg::PIN_SERVO[i], OUTPUT);
    analogWrite(cfg::PIN_MOTOR[i], 0);
    writePwm(cfg::PIN_SERVO[i], 0.0f);
  }
  pinMode(cfg::PIN_RC_ROLL, INPUT);
  pinMode(cfg::PIN_RC_PITCH, INPUT);
  pinMode(cfg::PIN_RC_THR, INPUT);
  pinMode(cfg::PIN_RC_YAW, INPUT);

  imu_ok = imuInit();
  failsafe.reset(millis());
  last_imu_ms = last_rate_ms = last_angle_ms = last_telem_ms = micros();
  Serial.println(F("# Phantom V-1 FC boot, IMU="));
}

void loop() {
  const uint32_t now_us = micros();
  const uint32_t now_ms = millis();

  // ---- 1. IMU @ 1 kHz ----
  const float imu_dt = (now_us - last_imu_ms) * 1e-6f;
  if (imu_dt >= 1.0f / cfg::IMU_RATE_HZ) {
    last_imu_ms = now_us;
    if (imuRead(imu)) {
      imu_ok = true;
    } else {
      imu_ok = false;
    }
    if (imu_ok) {
      ahrs.update(imu.gyro_dps[0], imu.gyro_dps[1], imu.gyro_dps[2],
                  imu.accel_g[0], imu.accel_g[1], imu.accel_g[2], imu_dt);
    }
  }

  // ---- 2. RC + failsafe check ----
  rc = rcRead();
  const FailsafeStatus fs = failsafe.update(now_ms, rc.ok, battery_v, imu_ok);

  if (fs.active) {
    // Reset controllers and outputs when failsafe is latched.
    rate_roll.reset(); rate_pitch.reset(); rate_yaw.reset();
    rate_sp[0] = rate_sp[1] = rate_sp[2] = 0.0f;
    pid_out[0] = pid_out[1] = pid_out[2] = 0.0f;
    MixerOutput safe{};
    applyOutputs(safe, true);
  } else {
    // ---- 3. Angle (outer) loop @ 250 Hz: angle error -> rate setpoint ----
    const float angle_dt = (now_us - last_angle_ms) * 1e-6f;
    if (angle_dt >= 1.0f / cfg::ANGLE_RATE_HZ) {
      last_angle_ms = now_us;
      const Attitude& att = ahrs.attitude();
      const float roll_target = clampf(rc.roll * cfg::MAX_ROLL_DEG, -cfg::MAX_ROLL_DEG, cfg::MAX_ROLL_DEG);
      const float pitch_target = clampf(rc.pitch * cfg::MAX_PITCH_DEG, -cfg::MAX_PITCH_DEG, cfg::MAX_PITCH_DEG);
      rate_sp[0] = clampf(cfg::ANGLE_KP_ROLL * (roll_target - att.roll_deg), -cfg::MAX_RATE_DPS, cfg::MAX_RATE_DPS);
      rate_sp[1] = clampf(cfg::ANGLE_KP_PITCH * (pitch_target - att.pitch_deg), -cfg::MAX_RATE_DPS, cfg::MAX_RATE_DPS);
      rate_sp[2] = clampf(rc.yaw * cfg::MAX_YAW_RATE_DPS, -cfg::MAX_YAW_RATE_DPS, cfg::MAX_YAW_RATE_DPS);
    }

    // ---- 4. Rate (inner) PID @ 500 Hz ----
    const float rate_dt = (now_us - last_rate_ms) * 1e-6f;
    if (rate_dt >= 1.0f / cfg::RATE_RATE_HZ) {
      last_rate_ms = now_us;
      pid_out[0] = rate_roll.update(rate_sp[0], imu.gyro_dps[0], rate_dt);
      pid_out[1] = rate_pitch.update(rate_sp[1], imu.gyro_dps[1], rate_dt);
      pid_out[2] = rate_yaw.update(rate_sp[2], imu.gyro_dps[2], rate_dt);

      ControlInput in{};
      in.throttle = clampf(rc.throttle, cfg::THROTTLE_MIN, cfg::THROTTLE_MAX);
      in.roll = pid_out[0];
      in.pitch = pid_out[1];
      in.yaw = pid_out[2];
      // WAM-1 mode (single pusher + X-tail): run the tail mix only.
      // For quad-plane, switch to mixQuadPlane(in, out).
      MixerOutput out{};
      mixXTail(in, out);
      applyOutputs(out, false);
    }
  }

  // ---- 5. Telemetry @ 10 Hz ----
  if (now_ms - last_telem_ms >= static_cast<uint32_t>(1000.0f / cfg::TELEM_RATE_HZ)) {
    last_telem_ms = now_ms;
    const Attitude& att = ahrs.attitude();
    TelemetryData td{};
    td.roll_deg = att.roll_deg;
    td.pitch_deg = att.pitch_deg;
    td.yaw_deg = att.yaw_deg;
    td.alt_m = alt_m;
    envRead(td.temp_c, td.humidity_pct, td.pressure_hpa, td.co2_ppm);
    td.battery_v = battery_v;
    td.rssi_dbm = rssi_dbm;
    td.sats = sats;
    td.failsafe = fs.active;
    td.imu_ok = imu_ok;
    td.link_ok = rc.ok;
    telemetrySend(td);
  }
}
