#include "mixer.h"

static float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

void clampMixer(MixerOutput& out) {
  for (int i = 0; i < 4; ++i) {
    out.motor[i] = clampf(out.motor[i], 0.0f, 1.0f);
    out.servo[i] = clampf(out.servo[i], -1.0f, 1.0f);
  }
}

void mixQuadX(const ControlInput& in, MixerOutput& out) {
  const float t = in.throttle;
  const float r = in.roll;
  const float p = in.pitch;
  const float y = in.yaw;
  //          throttle  roll  pitch  yaw
  out.motor[0] = t - r + p + y;  // front-right
  out.motor[1] = t + r + p - y;  // front-left
  out.motor[2] = t + r - p + y;  // rear-left
  out.motor[3] = t - r - p - y;  // rear-right
  for (int i = 0; i < 4; ++i) out.servo[i] = 0.0f;
  clampMixer(out);
}

void mixXTail(const ControlInput& in, MixerOutput& out) {
  const float elevator = in.pitch;  // all fins together
  const float rudder = in.yaw;      // left pair vs right pair
  const float aileron = in.roll;    // optional differential fin roll
  for (int i = 0; i < 4; ++i) out.motor[i] = 0.0f;
  out.servo[0] = elevator + rudder + aileron;  // UR
  out.servo[1] = elevator - rudder - aileron;  // UL
  out.servo[2] = elevator - rudder + aileron;  // LL
  out.servo[3] = elevator + rudder - aileron;  // LR
  clampMixer(out);
}

void mixQuadPlane(const ControlInput& in, MixerOutput& out) {
  ControlInput quad = in;
  quad.pitch = in.pitch;
  mixQuadX(quad, out);
  MixerOutput tail{};
  ControlInput wing{};
  wing.pitch = in.pitch;
  wing.yaw = in.yaw;
  wing.roll = 0.0f;
  mixXTail(wing, tail);
  for (int i = 0; i < 4; ++i) out.servo[i] = tail.servo[i];
  clampMixer(out);
}
