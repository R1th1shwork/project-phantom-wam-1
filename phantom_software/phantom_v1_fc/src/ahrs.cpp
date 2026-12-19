#include "ahrs.h"

#include <math.h>

static constexpr float RAD_TO_DEG = 57.2957795f;

ComplementaryAHRS::ComplementaryAHRS(float alpha)
    : alpha_(alpha), att_{0.0f, 0.0f, 0.0f} {}

void ComplementaryAHRS::reset() {
  att_ = {0.0f, 0.0f, 0.0f};
}

void ComplementaryAHRS::update(float gx_dps, float gy_dps, float gz_dps,
                               float ax_g, float ay_g, float az_g, float dt) {
  // Integrate gyro (deg/s * s = deg).
  const float roll_gyro = att_.roll_deg + gx_dps * dt;
  const float pitch_gyro = att_.pitch_deg + gy_dps * dt;

  // Accelerometer gives gravity direction; valid only when the specific force
  // magnitude is near 1 g (skip during high acceleration).
  const float acc_norm = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
  float roll_acc = att_.roll_deg;
  float pitch_acc = att_.pitch_deg;
  if (acc_norm > 0.75f && acc_norm < 1.25f) {
    roll_acc = atan2f(ay_g, az_g) * RAD_TO_DEG;
    pitch_acc = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * RAD_TO_DEG;
  }

  att_.roll_deg = alpha_ * roll_gyro + (1.0f - alpha_) * roll_acc;
  att_.pitch_deg = alpha_ * pitch_gyro + (1.0f - alpha_) * pitch_acc;
  att_.yaw_deg += gz_dps * dt;
  if (att_.yaw_deg > 180.0f) att_.yaw_deg -= 360.0f;
  if (att_.yaw_deg < -180.0f) att_.yaw_deg += 360.0f;
}
