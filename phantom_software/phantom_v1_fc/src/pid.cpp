#include "pid.h"

#include <math.h>

static float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

PID::PID(float kp, float ki, float kd, float out_min, float out_max,
         float i_min, float i_max, float d_lpf_hz)
    : kp_(kp), ki_(ki), kd_(kd), out_min_(out_min), out_max_(out_max),
      i_min_(i_min), i_max_(i_max), d_alpha_(d_lpf_hz), integral_(0.0f),
      prev_measurement_(0.0f), d_filtered_(0.0f), last_output_(0.0f), first_(true) {}

void PID::setGains(float kp, float ki, float kd) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
}

void PID::reset() {
  integral_ = 0.0f;
  prev_measurement_ = 0.0f;
  d_filtered_ = 0.0f;
  last_output_ = 0.0f;
  first_ = true;
}

float PID::update(float setpoint, float measurement, float dt) {
  if (dt <= 0.0f || dt > 0.25f) dt = 0.001f;
  const float error = setpoint - measurement;

  // Derivative on measurement (no setpoint kick), low-pass filtered.
  float d_raw = 0.0f;
  if (!first_) {
    d_raw = -(measurement - prev_measurement_) / dt;
  }
  first_ = false;
  const float d_cutoff_hz = d_alpha_ > 0.0f ? d_alpha_ : 1.0f;  // d_alpha_ holds cutoff in Hz
  const float rc = 1.0f / (2.0f * 3.14159265f * d_cutoff_hz);
  const float alpha = dt / (rc + dt);
  d_filtered_ += alpha * (d_raw - d_filtered_);
  prev_measurement_ = measurement;

  const float p_term = kp_ * error;
  const float d_term = kd_ * d_filtered_;
  const float candidate_integral = integral_ + ki_ * error * dt;
  const float unclamped = p_term + clampf(candidate_integral, i_min_, i_max_) + d_term;

  // Conditional integration: only integrate when the output is not saturated
  // in the same direction as the error.
  const bool saturating_high = unclamped > out_max_ && error > 0.0f;
  const bool saturating_low  = unclamped < out_min_ && error < 0.0f;
  if (!saturating_high && !saturating_low) {
    integral_ = clampf(candidate_integral, i_min_, i_max_);
  }

  const float out = clampf(p_term + integral_ + d_term, out_min_, out_max_);
  last_output_ = out;
  return out;
}
