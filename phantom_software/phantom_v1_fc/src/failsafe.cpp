#include "failsafe.h"

FailsafeMonitor::FailsafeMonitor(uint32_t rc_timeout_ms, float battery_low_v,
                                 uint32_t imu_timeout_ms, uint32_t recover_ms)
    : rc_timeout_ms_(rc_timeout_ms), battery_low_v_(battery_low_v),
      imu_timeout_ms_(imu_timeout_ms), recover_ms_(recover_ms),
      last_rc_ok_ms_(0), last_imu_ok_ms_(0), latched_(false), had_cause_(false),
      recover_start_ms_(0) {}

void FailsafeMonitor::reset(uint32_t now_ms) {
  last_rc_ok_ms_ = now_ms;
  last_imu_ok_ms_ = now_ms;
  latched_ = false;
  had_cause_ = false;
  recover_start_ms_ = now_ms;
}

FailsafeStatus FailsafeMonitor::update(uint32_t now_ms, bool rc_ok, float battery_v, bool imu_ok) {
  if (rc_ok) last_rc_ok_ms_ = now_ms;
  if (imu_ok) last_imu_ok_ms_ = now_ms;

  const uint32_t since_rc = now_ms - last_rc_ok_ms_;
  const uint32_t since_imu = now_ms - last_imu_ok_ms_;
  FailsafeStatus st{};
  st.rc_lost = since_rc > rc_timeout_ms_;
  st.battery_low = battery_v > 0.0f && battery_v < battery_low_v_;
  st.imu_bad = since_imu > imu_timeout_ms_;
  st.seconds_since_rc = since_rc / 1000.0f;

  // Latch on any cause. Release only after the cause is gone AND the system
  // stays healthy for recover_ms.
  const bool cause = st.rc_lost || st.battery_low || st.imu_bad;
  if (cause) {
    latched_ = true;
    recover_start_ms_ = now_ms;
  } else if (latched_) {
    if (had_cause_) {
      // First healthy sample: start the recovery timer now.
      recover_start_ms_ = now_ms;
    } else if (now_ms - recover_start_ms_ >= recover_ms_) {
      latched_ = false;
    }
  }
  had_cause_ = cause;
  st.active = latched_;
  return st;
}
