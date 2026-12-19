// Phantom V-1 FC configuration (Teensy 4.1)
#pragma once
#include <stdint.h>

namespace cfg {

// ---- loop rates (Hz) ----
constexpr float IMU_RATE_HZ   = 1000.0f;
constexpr float ANGLE_RATE_HZ = 250.0f;
constexpr float RATE_RATE_HZ  = 500.0f;
constexpr float TELEM_RATE_HZ = 10.0f;

// ---- pins ----
// I2C (ICM-20948, SCD40, VL53L0X): SDA=18, SCL=19 on Teensy 4.1 (Wire)
// Motors (quad-plane, PWM to ESCs): front-right, front-left, rear-left, rear-right
constexpr uint8_t PIN_MOTOR[4] = {6, 7, 8, 9};
// X-tail fin servos: upper-right, upper-left, lower-left, lower-right
constexpr uint8_t PIN_SERVO[4] = {2, 3, 4, 5};
// RC inputs (PWM channels for bench testing; replace with SBUS on Serial2 for flight)
constexpr uint8_t PIN_RC_ROLL  = 14;  // A0
constexpr uint8_t PIN_RC_PITCH = 15;  // A1
constexpr uint8_t PIN_RC_THR   = 16;  // A2
constexpr uint8_t PIN_RC_YAW   = 17;  // A3
// NRF24L01+ (SPI2): CE=10, CSN=11? Teensy SPI pins: MOSI=11, MISO=12, SCK=13
constexpr uint8_t PIN_NRF_CE   = 10;
constexpr uint8_t PIN_NRF_CSN  = 9;   // change if pin 9 is used by a motor

// ---- IMU mount / orientation (sign flips) ----
constexpr float GYRO_SIGN[3]  = {1.0f, 1.0f, 1.0f};
constexpr float ACCEL_SIGN[3] = {1.0f, 1.0f, 1.0f};

// ---- PID gains ----
// Angle loop (outer): error in degrees -> commanded body rate in deg/s
constexpr float ANGLE_KP_ROLL  = 4.5f;
constexpr float ANGLE_KP_PITCH = 4.5f;
// Rate loop (inner): error in deg/s -> mixer output in [-1, 1]
constexpr float RATE_KP_ROLL  = 0.0100f;
constexpr float RATE_KI_ROLL  = 0.1500f;
constexpr float RATE_KD_ROLL  = 0.00050f;
constexpr float RATE_KP_PITCH = 0.0100f;
constexpr float RATE_KI_PITCH = 0.1500f;
constexpr float RATE_KD_PITCH = 0.00050f;
constexpr float RATE_KP_YAW   = 0.0120f;
constexpr float RATE_KI_YAW   = 0.1500f;
constexpr float RATE_KD_YAW   = 0.00000f;

// ---- limits ----
constexpr float MAX_ROLL_DEG   = 35.0f;
constexpr float MAX_PITCH_DEG  = 25.0f;
constexpr float MAX_RATE_DPS   = 200.0f;
constexpr float MAX_YAW_RATE_DPS = 120.0f;
constexpr float THROTTLE_MIN   = 0.0f;
constexpr float THROTTLE_MAX   = 0.85f;   // headroom for attitude control
constexpr float SERVO_TRIM[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
constexpr float SERVO_LIMIT    = 0.60f;

// ---- failsafe ----
constexpr uint32_t RC_TIMEOUT_MS     = 500;
constexpr float    BATTERY_LOW_V     = 13.6f;   // 4S pack, 3.4 V per cell
constexpr uint32_t IMU_TIMEOUT_MS    = 100;
constexpr uint32_t FS_RECOVER_MS     = 1000;

}  // namespace cfg
