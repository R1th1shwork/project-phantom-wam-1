// Control mixer: pilot/attitude demands -> motor and fin servo commands.
#pragma once

struct ControlInput {
  float throttle;  // 0..1
  float roll;      // -1..1
  float pitch;     // -1..1
  float yaw;       // -1..1
};

struct MixerOutput {
  float motor[4];  // 0..1 each: FR, FL, RL, RR (quad X)
  float servo[4];  // -1..1 each: UR, UL, LL, LR (X-tail fins)
};

// Quad-X motor mix (motors only, servos neutral).
void mixQuadX(const ControlInput& in, MixerOutput& out);

// X-tail fixed-wing mix (4 fins: elevator = all, rudder = left/right split).
// Servo order: 0=UR, 1=UL, 2=LL, 3=LR.
void mixXTail(const ControlInput& in, MixerOutput& out);

// Combined quad-plane mix: motors from throttle/roll/pitch/yaw, fins from
// pitch/yaw (plus roll if ailerons are fitted; here fins only).
void mixQuadPlane(const ControlInput& in, MixerOutput& out);

void clampMixer(MixerOutput& out);
