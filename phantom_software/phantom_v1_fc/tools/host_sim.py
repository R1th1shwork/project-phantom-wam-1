"""Host-side check of the Phantom V-1 FC logic (Python mirror of the C++ math).

The C++ code needs the Teensy/PlatformIO toolchain, which is not installed on
this machine.  This script copies the same PID, AHRS, mixer and failsafe
equations so the control logic can be run and checked on a PC now.

Run:
    python tools/host_sim.py
"""
from __future__ import annotations

import math
from dataclasses import dataclass


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


class PID:
    """Same math as src/pid.cpp: D on measurement, D low-pass, conditional integral."""

    def __init__(self, kp, ki, kd, out_min=-1.0, out_max=1.0, i_min=-0.5, i_max=0.5, d_lpf_hz=30.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.i_min, self.i_max = i_min, i_max
        self.d_lpf_hz = d_lpf_hz
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_meas = 0.0
        self.d_filt = 0.0
        self.first = True

    def update(self, setpoint: float, meas: float, dt: float) -> float:
        if dt <= 0 or dt > 0.25:
            dt = 0.001
        err = setpoint - meas
        d_raw = 0.0 if self.first else -(meas - self.prev_meas) / dt
        self.first = False
        rc = 1.0 / (2 * math.pi * (self.d_lpf_hz if self.d_lpf_hz > 0 else 1.0))
        alpha = dt / (rc + dt)
        self.d_filt += alpha * (d_raw - self.d_filt)
        self.prev_meas = meas
        p = self.kp * err
        cand_i = self.integral + self.ki * err * dt
        unclamped = p + clamp(cand_i, self.i_min, self.i_max) + self.kd * self.d_filt
        if not ((unclamped > self.out_max and err > 0) or (unclamped < self.out_min and err < 0)):
            self.integral = clamp(cand_i, self.i_min, self.i_max)
        return clamp(p + self.integral + self.kd * self.d_filt, self.out_min, self.out_max)


def mix_xtail(throttle, roll, pitch, yaw):
    s = [
        clamp(pitch + yaw + roll, -1, 1),
        clamp(pitch - yaw - roll, -1, 1),
        clamp(pitch - yaw + roll, -1, 1),
        clamp(pitch + yaw - roll, -1, 1),
    ]
    return [0.0] * 4, s


def mix_quad_x(throttle, roll, pitch, yaw):
    return [clamp(throttle - roll + pitch + yaw, 0, 1),
            clamp(throttle + roll + pitch - yaw, 0, 1),
            clamp(throttle + roll - pitch + yaw, 0, 1),
            clamp(throttle - roll - pitch - yaw, 0, 1)], [0.0] * 4


@dataclass
class Failsafe:
    rc_timeout_s: float = 0.5
    battery_low_v: float = 13.6
    imu_timeout_s: float = 0.1
    recover_s: float = 1.0

    def __post_init__(self):
        self.last_rc = 0.0
        self.last_imu = 0.0
        self.latched = False
        self.had_cause = False
        self.recover_start = 0.0

    def update(self, now: float, rc_ok: bool, battery_v: float, imu_ok: bool) -> bool:
        if rc_ok:
            self.last_rc = now
        if imu_ok:
            self.last_imu = now
        rc_lost = (now - self.last_rc) > self.rc_timeout_s
        battery_low = 0 < battery_v < self.battery_low_v
        imu_bad = (now - self.last_imu) > self.imu_timeout_s
        cause = rc_lost or battery_low or imu_bad
        if cause:
            self.latched = True
            self.recover_start = now
        elif self.latched:
            if self.had_cause:
                self.recover_start = now       # first healthy sample -> start timer
            elif now - self.recover_start >= self.recover_s:
                self.latched = False
        self.had_cause = cause
        return self.latched


def simulate_rate_step(target_dps=50.0, duration=1.5, dt=0.002, a_max=800.0, tau=0.15):
    """Closed-loop body rate step: PID -> rate dynamics -> gyro measurement."""
    pid = PID(kp=0.010, ki=0.150, kd=0.0005, d_lpf_hz=30.0)
    omega = 0.0
    outputs = []
    for k in range(int(duration / dt)):
        u = pid.update(target_dps, omega, dt)
        domega = a_max * u - omega / tau
        omega += domega * dt
        outputs.append((k * dt, omega, u))
    return outputs


def simulate_attitude_hold(pitch_target=10.0, duration=2.0, dt=0.002):
    """Outer angle loop (P) + inner rate loop (PID) on a pitch plant."""
    angle_kp = 4.5
    rate_pid = PID(kp=0.010, ki=0.150, kd=0.0005, d_lpf_hz=30.0)
    theta = 0.0
    omega = 0.0
    for k in range(int(duration / dt)):
        rate_sp = clamp(angle_kp * (pitch_target - theta), -200, 200)
        u = rate_pid.update(rate_sp, omega, dt)
        omega += (800.0 * u - omega / 0.15) * dt
        theta += omega * dt
    return theta, omega


def main() -> int:
    ok = True
    print("== PID rate step: 0 -> 50 deg/s ==")
    data = simulate_rate_step()
    final = data[-1][1]
    peak = max(w for _, w, _ in data)
    overshoot = (peak - 50.0) / 50.0 * 100.0
    settle_t = next(t for t in sorted(data, reverse=True) if abs(t[1] - 50) > 2.5)[0]
    print(f"final rate: {final:.2f} deg/s  peak: {peak:.2f}  overshoot: {overshoot:.1f}%  settle(+-5%): {settle_t:.2f} s")
    ok &= abs(final - 50.0) < 1.0 and overshoot < 25.0

    print("\n== Attitude hold: pitch 0 -> 10 deg ==")
    theta, omega = simulate_attitude_hold()
    print(f"final pitch: {theta:.2f} deg  final rate: {omega:.2f} deg/s")
    ok &= abs(theta - 10.0) < 0.5

    print("\n== Mixer (X-tail) ==")
    m, s = mix_xtail(0.0, 0.0, 0.5, 0.2)
    print("elevator 0.5 + rudder 0.2 -> servos", [round(x, 2) for x in s])
    ok &= s == [0.7, 0.3, 0.3, 0.7]
    m, s = mix_xtail(0.0, 0.0, -2.0, -2.0)
    print("saturation test -> servos", s)
    ok &= all(-1.0 <= x <= 1.0 for x in s)

    print("\n== Mixer (quad X) ==")
    m, s = mix_quad_x(0.5, 0.1, 0.05, -0.02)
    print("thr 0.5, roll 0.1, pitch 0.05, yaw -0.02 -> motors", [round(x, 2) for x in m])
    ok &= all(0.0 <= x <= 1.0 for x in m) and len(set(m)) == 4

    print("\n== Failsafe ==")
    fs = Failsafe()
    fs.update(0.0, True, 16.0, True)
    state_ok = fs.update(0.2, True, 16.0, True)
    state_lost = fs.update(0.8, False, 16.0, True)        # RC silent for 0.8 s
    state_still = fs.update(2.0, True, 16.0, True)        # first healthy sample, still latched
    state_clear = fs.update(3.1, True, 16.0, True)        # healthy > 1 s -> release
    state_batt = fs.update(3.2, True, 13.0, True)         # low battery -> latch
    print(f"normal={state_ok}  rc_lost={state_lost}  after_1s_ok={state_still}  released={state_clear}  low_batt={state_batt}")
    ok &= (not state_ok) and state_lost and state_still and (not state_clear) and state_batt

    print("\nRESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
