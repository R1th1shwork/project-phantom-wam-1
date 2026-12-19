// Failsafe monitor: RC loss, low battery, stale IMU.
#pragma once
#include <stdint.h>

struct FailsafeStatus {
  bool rc_lost;
  bool battery_low;
  bool imu_bad;
  bool active;           // any of the above
  float seconds_since_rc;
};

class FailsafeMonitor {
 public:
  FailsafeMonitor(uint32_t rc_timeout_ms, float battery_low_v,
                  uint32_t imu_timeout_ms, uint32_t recover_ms);
  void reset(uint32_t now_ms);
  FailsafeStatus update(uint32_t now_ms, bool rc_ok, float battery_v, bool imu_ok);

 private:
  uint32_t rc_timeout_ms_;
  float battery_low_v_;
  uint32_t imu_timeout_ms_;
  uint32_t recover_ms_;
  uint32_t last_rc_ok_ms_;
  uint32_t last_imu_ok_ms_;
  bool latched_;
  bool had_cause_;
  uint32_t recover_start_ms_;
};
