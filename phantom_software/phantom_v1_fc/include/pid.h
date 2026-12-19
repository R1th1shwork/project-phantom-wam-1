// PID controller with anti-windup, derivative-on-measurement and D low-pass.
#pragma once

class PID {
 public:
  PID(float kp = 0.0f, float ki = 0.0f, float kd = 0.0f,
      float out_min = -1.0f, float out_max = 1.0f,
      float i_min = -0.5f, float i_max = 0.5f, float d_lpf_hz = 30.0f);

  void setGains(float kp, float ki, float kd);
  void reset();
  // setpoint / measurement in the same unit, dt in seconds.
  float update(float setpoint, float measurement, float dt);
  float integral() const { return integral_; }
  float lastOutput() const { return last_output_; }

 private:
  float kp_, ki_, kd_;
  float out_min_, out_max_;
  float i_min_, i_max_;
  float d_alpha_;
  float integral_;
  float prev_measurement_;
  float d_filtered_;
  float last_output_;
  bool first_;
};
