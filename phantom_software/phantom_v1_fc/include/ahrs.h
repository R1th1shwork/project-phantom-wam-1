// Complementary-filter attitude estimate (gyro + accelerometer).
// Yaw is gyro-only here (no magnetometer); M10 compass can be added later.
#pragma once

struct Attitude {
  float roll_deg;
  float pitch_deg;
  float yaw_deg;
};

class ComplementaryAHRS {
 public:
  explicit ComplementaryAHRS(float alpha = 0.98f);
  void reset();
  void update(float gx_dps, float gy_dps, float gz_dps,
              float ax_g, float ay_g, float az_g, float dt);
  const Attitude& attitude() const { return att_; }

 private:
  float alpha_;
  Attitude att_;
};
