"""WAM-1 VTOL-CR (v2): shared flight model and controller for the tail-sitter.

Used by both backends:
  * tools/sim_local.py   - stand-alone 6-DOF check on the PC (RK4)
  * tools/gz_run.py      - Gazebo Sim run (rigid body in Gazebo, forces
                           applied with ApplyLinkWrench over gz-transport)

Concept: WAM-1 v38 pusher X-tail airframe.  The pusher motor is replaced by
one coaxial counter-rotating pair (two 10x4.7 props, opposite spin) on a
2-axis thrust-vector gimbal at the BACK of the aircraft (tail cone), where
the pusher was.  The aircraft sits and takes off on its tail on four landing
pegs on the X-tail tips, climbs vertically, pitches over to wing-borne flight
with the same coaxial pair as the pusher, and lands back on its tail.

The four X-tail flaps and the two wing flaperons (ailerons) are separate
hinged surfaces.  Their deflections are real: the aero model computes the
force and moment of every deflected surface in the airflow, in the tail-sit
vertical attitude and in wing-borne flight.

Frames (Gazebo ENU): x forward, y left, z up.  Body x forward (nose), y left,
z dorsal.  Everything is SI units.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np


# ----------------------------------------------------------------------------
# Parameters (sources: WAM1_Simulation_Report.md, 13 Dec 2026, build C)
# ----------------------------------------------------------------------------
@dataclass
class Params:
    mass: float = 1.55            # kg, build C 1.29 kg + 0.26 kg VTOL kit (assumed)
    g: float = 9.81
    rho: float = 1.225
    Ixx: float = 0.072            # roll (about body x)
    Iyy: float = 0.108            # pitch (about body y)
    Izz: float = 0.180            # yaw (about body z)
    # wing (WAM1_Simulation_Report, build C)
    S: float = 0.1346             # m^2, with flaperons
    b: float = 0.994              # m span
    MAC: float = 0.1451           # m
    CL0: float = 0.32
    CLa: float = 5.44             # per rad
    alpha_lin: float = 0.14       # rad, end of linear lift
    alpha_stall: float = 0.24     # rad, CLmax point
    CLmax: float = 1.25
    CD0: float = 0.040
    k_ind: float = 0.049
    CY_b: float = -0.55
    Cl_b: float = -0.068
    Clp: float = -0.45
    Cmq: float = -10.0
    Cnr: float = -0.12
    x_w: float = 0.007
    z_w: float = 0.020
    # wing flaperons (ailerons): 3 printed parts per side, hinge at x = -0.071 m
    S_a: float = 0.0151           # m^2 per side (0.368 m x 0.041 m)
    x_a: float = -0.092           # m, centre of pressure behind the hinge
    y_a: float = 0.231            # m, mid span of the flaperon
    CLa_a: float = 2.2            # per rad (assumed, flat-plate estimate)
    da_max: float = 0.35          # rad (20 deg)
    # X-tail: 4 fins at +-45 deg, each with its own hinged flap (v36)
    S_fin: float = 0.0141         # m^2 per fin
    x_t: float = -0.430           # m, fin centre of pressure
    r_t: float = 0.070            # m, radial position of the fin centre of pressure
    CLa_t: float = 3.2            # per rad (3D fin lift slope)
    alpha_t_max: float = 0.60     # rad clamp on the fin angle of attack
    downwash: float = 0.50        # wing downwash factor at the tail
    de_max: float = 0.45          # rad (26 deg) per flap, hinge about the diagonal
    # coaxial thrust-vector unit at the back
    x_m: float = -0.520           # m, thrust line (mid of the two rotor planes)
    T_max_each: float = 14.0      # N per rotor at full throttle (assumed)
    kQ: float = 0.030             # rotor torque / thrust (m), yaw by differential
    v_h: float = 26.0             # m/s, airspeed where prop thrust falls to zero
    gimbal_max: float = 0.38      # rad (~22 deg) tilt of the vector unit
    # tail-sitter ground stance: X-tail landing pegs reach x = -0.565 m
    z_rest: float = 0.565         # m, CG height when standing on the pegs


# ----------------------------------------------------------------------------
# Quaternion helpers (w, x, y, z)
# ----------------------------------------------------------------------------
def quat_norm(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    return q / n if n > 1e-12 else np.array([1.0, 0.0, 0.0, 0.0])


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quat_to_R(q: np.ndarray) -> np.ndarray:
    w, x, y, z = quat_norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def R_to_quat(R: np.ndarray) -> np.ndarray:
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return quat_norm(np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s,
                                   (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]))
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return quat_norm(np.array([(R[2, 1] - R[1, 2]) / s, 0.25 * s,
                                   (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]))
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return quat_norm(np.array([(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s,
                                   0.25 * s, (R[1, 2] + R[2, 1]) / s]))
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return quat_norm(np.array([(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s,
                               (R[1, 2] + R[2, 1]) / s, 0.25 * s]))


def euler_to_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R = Rz(yaw) * Ry(-pitch) * Rx(roll); pitch > 0 = nose up, roll > 0 = right wing down."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(-pitch / 2), math.sin(-pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return quat_norm(np.array([
        cy * cp * cr + sy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        cy * sp * cr + sy * cp * sr,
        sy * cp * cr - cy * sp * sr,
    ]))


def euler_from_R(R: np.ndarray):
    """Returns (roll, pitch, yaw) for R = Rz(yaw) * Ry(-pitch) * Rx(roll)."""
    roll = math.atan2(R[2, 1], R[2, 2])
    pitch = math.asin(max(-1.0, min(1.0, R[2, 0])))
    yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def smoothstep(s: float) -> float:
    s = max(0.0, min(1.0, s))
    return s * s * (3.0 - 2.0 * s)


def R_from_axis_heading(b1: np.ndarray, psi: float) -> np.ndarray:
    """Rotation with body x along b1 (world) and body y horizontal at heading psi.

    psi = 0 -> body y points to world +Y; at hover (b1 = +Z) the dorsal side
    faces world -X, so the nose pitches forward toward +X into cruise.
    """
    b1 = np.asarray(b1, dtype=float)
    b1 = b1 / max(float(np.linalg.norm(b1)), 1e-9)
    y_h = np.array([-math.sin(psi), math.cos(psi), 0.0])
    b2 = y_h - float(np.dot(y_h, b1)) * b1
    n2 = float(np.linalg.norm(b2))
    if n2 < 1e-5:
        b2 = np.array([0.0, 1.0, 0.0]) - b1[1] * b1
        b2 = b2 / max(float(np.linalg.norm(b2)), 1e-9)
    else:
        b2 = b2 / n2
    b3 = np.cross(b1, b2)
    return np.column_stack([b1, b2, b3])


def rot_error(R: np.ndarray, R_des: np.ndarray) -> np.ndarray:
    """Rotation vector in body frame that takes R to R_des."""
    Re = R.T @ R_des
    c = max(-1.0, min(1.0, 0.5 * (float(np.trace(Re)) - 1.0)))
    ang = math.acos(c)
    v = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    if ang < 1e-6:
        return 0.5 * v
    if ang > math.pi - 1e-3:
        # near 180 deg: use the symmetric part for a stable axis
        A = 0.5 * (Re + np.eye(3))
        ax = np.sqrt(np.maximum(np.diag(A), 0.0))
        k = int(np.argmax(ax))
        if ax[k] > 1e-6 and np.linalg.norm(v) < 1e-6:
            ax = np.sign(np.array([A[k, 1], A[k, 2], A[k, 0]]) + 1e-12) * 0.0
        return ang * (0.5 * v) / 0.5 if np.linalg.norm(v) > 1e-6 else np.zeros(3)
    return v * (ang / (2.0 * math.sin(ang)))


def gimbal_axis(dp: float, dy: float) -> np.ndarray:
    """Thrust axis in body frame = Rz(dy) * Ry(-dp) * x.

    Matches the Gazebo joint chain: yaw joint (about body z) first, then the
    tilt joint (about the yaw link's y axis).  dp > 0 tilts toward dorsal
    (+z), dy > 0 toward +y.
    """
    return np.array([math.cos(dy) * math.cos(dp), math.sin(dy) * math.cos(dp), math.sin(dp)])


# ----------------------------------------------------------------------------
# Aerodynamics + propulsion
# ----------------------------------------------------------------------------
# X-tail fins: (side of y, side of z, unit outward normal, unit radial position)
FINS = (
    ("UR", -1.0, +1.0),
    ("UL", +1.0, +1.0),
    ("LL", +1.0, -1.0),
    ("LR", -1.0, -1.0),
)
SQ2 = math.sqrt(0.5)


def flap_deflections(de: float, dr: float) -> dict:
    """Elevator / rudder commands -> the four individual X-tail flap angles."""
    # Upper fins push along +z for de > 0, lower fins along -z for de < 0,
    # so all four fins give the same elevator direction.
    return {
        "UR": de - dr,
        "UL": de + dr,
        "LL": -de + dr,
        "LR": -de - dr,
    }


def aero_body(v_b: np.ndarray, omega: np.ndarray, ctrl: dict, P: Params):
    """Wing + flaperon + X-tail (4 fins, 4 flaps) forces and moments, body frame."""
    F = np.zeros(3)
    M = np.zeros(3)
    V = float(np.linalg.norm(v_b))
    info = {"V": V, "alpha": 0.0, "beta": 0.0, "q_dyn": 0.0, "CL": 0.0, "CD": 0.0}
    if V < 0.15:
        return F, M, info

    u, v, w = v_b
    # z is up here, so a nose-up attitude (velocity below body x) is w < 0
    # and that is positive angle of attack.
    alpha = math.atan2(-w, u)
    beta = math.atan2(v, math.hypot(u, w))
    q_dyn = 0.5 * P.rho * V * V
    vhat = v_b / V

    aa = abs(alpha)
    if aa <= P.alpha_lin:
        CL = P.CL0 + P.CLa * alpha
    elif aa <= P.alpha_stall:
        cl_end = P.CL0 + P.CLa * math.copysign(P.alpha_lin, alpha)
        t = smoothstep((aa - P.alpha_lin) / (P.alpha_stall - P.alpha_lin))
        CL = cl_end + (math.copysign(P.CLmax, alpha) - cl_end) * t
    else:
        CL = math.copysign(P.CLmax * math.exp(-0.5 * (aa - P.alpha_stall)), alpha)
    CD = P.CD0 + P.k_ind * CL * CL + 0.9 * max(0.0, aa - P.alpha_stall)

    ez = np.array([0.0, 0.0, 1.0])
    lift_dir = ez - np.dot(ez, vhat) * vhat
    ln = np.linalg.norm(lift_dir)
    lift_dir = lift_dir / ln if ln > 1e-6 else ez

    # wing (includes the flaperon area)
    F_wing = q_dyn * P.S * (CL * lift_dir - CD * vhat) + np.array([0.0, q_dyn * P.S * P.CY_b * beta, 0.0])
    r_w = np.array([P.x_w, 0.0, P.z_w])
    F += F_wing
    M += np.cross(r_w, F_wing)

    # rate damping + dihedral
    fac_r = q_dyn * P.S * P.b
    fac_p = q_dyn * P.S * P.MAC
    vd = max(V, 0.5)
    M[0] += fac_r * (P.Cl_b * beta + P.Clp * omega[0] * P.b / (2 * vd))
    M[1] += fac_p * (P.Cmq * omega[1] * P.MAC / (2 * vd))
    M[2] += fac_r * (P.Cnr * omega[2] * P.b / (2 * vd))

    # wing flaperons: real hinged surfaces.  da > 0 = left TE down, right TE up
    # (left wing lift up -> roll right).
    da = float(ctrl.get("da", 0.0))
    d_left, d_right = da, -da
    dl = q_dyn * P.S_a * P.CLa_a
    F_a = np.array([0.0, 0.0, dl * (d_left + d_right)])
    r_a = np.array([P.x_a, 0.0, 0.0])
    F += F_a
    M += np.cross(r_a, F_a)
    M[0] += P.y_a * dl * (d_left - d_right)
    M[1] += -P.x_a * dl * (d_left + d_right)

    # X-tail: four fins at +-45 deg, each with its own flap.  The wing
    # downwash lowers the vertical crossflow at the tail.
    defl = flap_deflections(float(ctrl.get("de", 0.0)), float(ctrl.get("dr", 0.0)))
    w_t = w * (1.0 - P.downwash)
    for code, sy, sz in FINS:
        n = np.array([0.0, sy * SQ2, sz * SQ2])
        vn = v * n[1] + w_t * n[2]
        a_i = math.atan2(-vn, u) + defl[code]
        a_i = max(-P.alpha_t_max, min(P.alpha_t_max, a_i))
        L_i = q_dyn * P.S_fin * P.CLa_t * a_i
        F_i = L_i * n
        r_i = np.array([P.x_t, sy * P.r_t * SQ2, sz * P.r_t * SQ2])
        F += F_i
        M += np.cross(r_i, F_i)

    info.update({"alpha": alpha, "beta": beta, "q_dyn": q_dyn, "CL": CL, "CD": CD})
    return F, M, info


def surface_matrix(v_b: np.ndarray, omega: np.ndarray, P: Params) -> np.ndarray:
    """3x3 matrix: columns = body moment per rad of (de, dr, da) at zero deflection."""
    eps = 0.02
    zero = {"de": 0.0, "dr": 0.0, "da": 0.0}
    _, M0, _ = aero_body(v_b, omega, zero, P)
    cols = []
    for key in ("de", "dr", "da"):
        c = {"de": 0.0, "dr": 0.0, "da": 0.0}
        c[key] = eps
        _, Ma, _ = aero_body(v_b, omega, c, P)
        cols.append((Ma - M0) / eps)
    return np.column_stack(cols)


def propulsion_body(v_b: np.ndarray, ctrl: dict, P: Params):
    """Rear coaxial thrust-vector unit.  Returns (F, M, info)."""
    dp = float(ctrl.get("dp", 0.0))
    dy = float(ctrl.get("dy", 0.0))
    T_top = float(ctrl.get("T_top", 0.0))
    T_bot = float(ctrl.get("T_bot", 0.0))
    axis = gimbal_axis(dp, dy)
    adv = max(0.0, 1.0 - max(0.0, float(v_b[0])) / P.v_h)
    T = (T_top + T_bot)
    F_rot = T * adv * axis
    r_m = np.array([P.x_m, 0.0, 0.0])
    F = F_rot
    M = np.cross(r_m, F_rot)
    M[0] += P.kQ * (T_top - T_bot)          # reaction torque of the coaxial pair
    return F, M, {"T_rot": T * adv, "T_static": T, "adv": adv, "axis": axis}


def total_wrench(v_b: np.ndarray, omega: np.ndarray, ctrl: dict, P: Params):
    Fa, Ma, ia = aero_body(v_b, omega, ctrl, P)
    Fp, Mp, ip = propulsion_body(v_b, ctrl, P)
    info = dict(ia)
    info.update(ip)
    return Fa + Fp, Ma + Mp, info


# ----------------------------------------------------------------------------
# Controller
# ----------------------------------------------------------------------------
PHASES = ["IDLE", "TAKEOFF", "HOLD", "TRANSITION", "CRUISE", "TRANSITION_BACK",
          "HOVER_RETURN", "DESCENT", "LANDED", "DONE"]

WAYPOINTS = [
    (75.0, 0.0, 22.0),
    (120.0, 0.0, 22.0),
    (160.0, 40.0, 22.0),
    (125.0, 85.0, 22.0),
    (45.0, 85.0, 22.0),
    (30.0, 60.0, 22.0),
    (0.0, 8.0, 21.0),
]

ZERO_CTRL = {"dp": 0.0, "dy": 0.0, "T_top": 0.0, "T_bot": 0.0,
             "de": 0.0, "dr": 0.0, "da": 0.0}


class Controller:
    """Tail-sitter controller: hover on the vectored coaxial unit, pitch-over,
    wing-borne cruise on the hinged surfaces, pitch-up and landing on the tail."""

    def __init__(self, P: Optional[Params] = None, waypoints=None,
                 pad=(0.0, 0.0)):
        self.P = P or Params()
        self.wp = list(waypoints if waypoints is not None else WAYPOINTS)
        self.pad = np.array([pad[0], pad[1], 0.0])
        self.z_rest = self.P.z_rest
        self.phase = "IDLE"
        self.t_phase = 0.0
        self.t_cruise = 0.0
        self.wp_i = 0
        self.i_v = 0.0
        self.x_ref = 0.0
        self.z_ref = 20.0
        self.log = []
        # gains
        self.kp_xy = 0.85
        self.kd_xy = 1.5
        self.kd_z = 2.4
        self.vz_up = 2.0
        self.vz_down = 1.15
        self.kp_att = 20.0
        self.kd_att = 7.5
        self.kp_att_back = 14.0      # softer attitude gains during the pitch-up flare
        self.kd_att_back = 10.0
        self.k_psi = 1.6
        self.max_bank = 0.55          # rad (31 deg)
        self.v_cruise = 17.0
        self.v_switch = 14.5          # m/s, wing-borne hand-over at the end of the pitch-over
        self.t_trans = 9.0            # s, pitch-over duration
        self.tau_end = math.radians(78.0)   # body tilt from vertical at the end of the pitch-over
        self.r_back = 55.0            # m, align with the pad / start the pitch-up this far out
        # pitch-up (TRANSITION_BACK): brake the speed with a ramped backward
        # acceleration; the thrust tilt (and so the body pitch-up) stays small
        self.k_v0 = 0.10              # 1/s, backward accel per m/s at the start
        self.k_v1 = 0.40              # 1/s, ... after the ramp
        self.t_back_ramp = 5.0        # s, ramp time of the braking gain
        self.kp_back = 0.30           # 1/s^2, position pull toward the pad
        self.a_back0 = 2.0            # m/s^2, horizontal demand limit at the start
        self.a_back1 = 5.0            # m/s^2, horizontal demand limit after the ramp
        self.tilt_rate_back = 0.50    # rad/s, slew limit of the thrust axis in the pitch-up
        self.wp_switch_r = 20.0
        self.look_ahead = 22.0         # m, carrot distance along the leg
        self.z_hover = 20.0
        self.last_info = {}

    # ------------------------------------------------------------------
    def _set_phase(self, phase: str):
        self.phase = phase
        self.t_phase = 0.0
        if phase == "TRANSITION":
            self.x_ref = float(self._last_p[0]) if hasattr(self, "_last_p") else 0.0
            self.z_ref = max(self.z_hover, float(self._last_p[2])) if hasattr(self, "_last_p") else self.z_hover
        if phase == "CRUISE":
            self.t_cruise = 0.0
            self.wp_i = 0
            self.i_v = 0.0
        if phase == "TRANSITION_BACK":
            # tail-sit about the vertical axis keeps the heading it arrives with
            self.heading_hold = getattr(self, "_last_yaw", 0.0)
        if phase == "LANDED":
            self.t_landed = 0.0

    def _accel_demand(self, p_t, v_t, p, v, a_xy_max, vz_down):
        e = p_t - p
        a = np.zeros(3)
        a[0] = self.kp_xy * max(-10.0, min(10.0, e[0])) + self.kd_xy * (v_t[0] - v[0])
        a[1] = self.kp_xy * max(-10.0, min(10.0, e[1])) + self.kd_xy * (v_t[1] - v[1])
        h = math.hypot(a[0], a[1])
        if h > a_xy_max:
            a[0] *= a_xy_max / h
            a[1] *= a_xy_max / h
        vz_cmd = max(-vz_down, min(self.vz_up, 0.9 * e[2]))
        a[2] = self.kd_z * (vz_cmd - v[2])
        return a

    # ------------------------------------------------------------------
    def step(self, dt: float, p: np.ndarray, v: np.ndarray, q: np.ndarray,
             omega: np.ndarray):
        """One controller step.  State: world position/velocity, body->world quat, body rates."""
        P = self.P
        p = np.asarray(p, dtype=float)
        v = np.asarray(v, dtype=float)
        q = quat_norm(q)
        omega = np.asarray(omega, dtype=float)
        self._last_p = p.copy()

        R = quat_to_R(q)
        v_b = R.T @ v
        V = float(np.linalg.norm(v_b))
        q_dyn = 0.5 * P.rho * V * V
        roll, pitch, yaw = euler_from_R(R)
        tilt_w = math.acos(max(-1.0, min(1.0, float(R[2, 0]))))   # body x from world up
        self._last_yaw = yaw
        self._last_p2 = p.copy()
        z = float(p[2])
        self.t_phase += dt

        # ---------------- phase machine ----------------
        ph = self.phase
        if ph == "IDLE":
            if self.t_phase >= 1.0:
                self._set_phase("TAKEOFF")
        elif ph == "TAKEOFF":
            if z > self.z_hover - 0.6 and abs(v[2]) < 0.7 and self.t_phase > 1.2:
                self._set_phase("HOLD")
        elif ph == "HOLD":
            if self.t_phase >= 1.5:
                self._set_phase("TRANSITION")
        elif ph == "TRANSITION":
            if (self.t_phase >= self.t_trans and V >= self.v_switch) or self.t_phase >= self.t_trans + 6.0:
                self._set_phase("CRUISE")
        elif ph == "CRUISE":
            self.t_cruise += dt
            while self.wp_i < len(self.wp) - 1:
                tx, ty, _ = self.wp[self.wp_i]
                dx, dy = tx - p[0], ty - p[1]
                dist = math.hypot(dx, dy)
                # switch when close to the waypoint, or when it is already
                # passed along the leg
                px, py = (self.wp[self.wp_i - 1][0], self.wp[self.wp_i - 1][1]) if self.wp_i > 0 else (self.pad[0], self.pad[1])
                ux, uy = tx - px, ty - py
                leg = max(math.hypot(ux, uy), 1e-6)
                s_leg = ((p[0] - px) * ux + (p[1] - py) * uy) / leg
                if dist < self.wp_switch_r or s_leg > leg:
                    self.wp_i += 1
                else:
                    break
            d_pad = math.hypot(p[0] - self.pad[0], p[1] - self.pad[1])
            closing = ((self.pad[0] - p[0]) * v[0] + (self.pad[1] - p[1]) * v[1]) / max(d_pad * max(V, 0.1), 1e-6)
            psi_path = math.atan2(v[1], v[0]) if math.hypot(v[0], v[1]) > 1.0 else yaw
            e_psi_pad = wrap_pi(math.atan2(self.pad[1] - p[1], self.pad[0] - p[0]) - psi_path)
            # last leg: wings level, nose on the pad -> start the pitch-up
            if (self.t_cruise > 6.0 and d_pad < self.r_back and closing > 0.6
                    and abs(roll) < 0.30 and abs(e_psi_pad) < 0.15 and d_pad > 12.0):
                self._set_phase("TRANSITION_BACK")
        elif ph == "TRANSITION_BACK":
            if (V < 3.0 and tilt_w < math.radians(15.0)) or self.t_phase > 9.0:
                self._set_phase("HOVER_RETURN")
        elif ph == "HOVER_RETURN":
            d_pad = math.hypot(p[0] - self.pad[0], p[1] - self.pad[1])
            if d_pad < 1.2 and math.hypot(v[0], v[1]) < 0.6 and self.t_phase > 1.0:
                self._set_phase("DESCENT")
        elif ph == "DESCENT":
            if z < self.z_rest + 0.035 and v[2] < 0.35:
                self._set_phase("LANDED")
        elif ph == "LANDED":
            self.t_landed += dt
            if self.t_landed >= 2.0:
                self._set_phase("DONE")

        ph = self.phase

        # ---------------- idle phases ----------------
        if ph in ("IDLE", "LANDED", "DONE"):
            tele = {"phase": ph, "t_phase": self.t_phase, "V": V, "alpha_deg": 0.0,
                    "beta_deg": 0.0, "roll_deg": math.degrees(roll),
                    "pitch_deg": math.degrees(pitch), "yaw_deg": math.degrees(yaw),
                    "tilt_deg": math.degrees(tilt_w), "gp_deg": 0.0, "gy_deg": 0.0,
                    "T_total": 0.0, "T_top": 0.0, "T_bot": 0.0, "T_pusher": 0.0,
                    "u_top": 0.0, "u_bot": 0.0, "de_deg": 0.0, "dr_deg": 0.0, "da_deg": 0.0,
                    "du_deg": 0.0, "dl_deg": 0.0, "tw": 0.0, "chi": 0.0, "alt": z,
                    "x": p[0], "y": p[1], "vz": v[2], "vx": v[0], "vy": v[1],
                    "roll_des_deg": 0.0, "pitch_des_deg": math.degrees(pitch)}
            self.last_info = tele
            return dict(ZERO_CTRL), tele

        # ---------------- guidance ----------------
        cruise = ph == "CRUISE"
        scheduled = ph == "TRANSITION"
        psi_des = 0.0
        F_des_w = None
        v_target = self.v_cruise
        alt_t = self.z_hover
        roll_des = 0.0
        pitch_des = math.pi / 2 - tilt_w
        omega_des = np.zeros(3)
        tau_dot = 0.0

        if ph in ("TAKEOFF", "HOLD"):
            p_t = np.array([self.pad[0], self.pad[1], self.z_hover])
            v_t = np.zeros(3)
            a_des = self._accel_demand(p_t, v_t, p, v, 3.0, 1.0)
            F_des_w = P.mass * (a_des + np.array([0.0, 0.0, P.g]))
            R_des = R_from_axis_heading(F_des_w / max(float(np.linalg.norm(F_des_w)), 1e-6), 0.0)
            p_t = None
        elif scheduled:
            s = max(0.0, min(1.0, self.t_phase / self.t_trans))
            tau = self.tau_end * smoothstep(s)
            tau_dot = self.tau_end * 6.0 * s * (1.0 - s) / self.t_trans
            omega_des = np.array([0.0, tau_dot, 0.0])     # scheduled pitch-over rate
            b1 = np.array([math.sin(tau), 0.0, math.cos(tau)])
            R_des = R_from_axis_heading(b1, 0.0)
            s2 = max(0.0, min(1.0, (self.t_phase - 0.08 * self.t_trans) / (0.92 * self.t_trans)))
            v_ref = self.v_cruise * smoothstep(s2)
            self.x_ref += v_ref * dt
            a_ff = self.v_cruise * 6.0 * s2 * (1.0 - s2) / (0.92 * self.t_trans)
            p_t = np.array([self.x_ref, 0.0, self.z_ref])
            v_t = np.array([v_ref, 0.0, 0.0])
            a_des = self._accel_demand(p_t, v_t, p, v, 3.0, 1.5)
            a_des[0] += a_ff
            F_des_w = P.mass * (a_des + np.array([0.0, 0.0, P.g]))
        elif cruise:
            tx, ty, tz = self.wp[self.wp_i]
            alt_t = tz
            # carrot-on-track guidance: aim at a point a short look-ahead
            # along the leg from the previous waypoint to the current one
            ax, ay = (self.wp[self.wp_i - 1][0], self.wp[self.wp_i - 1][1]) if self.wp_i > 0 else (self.pad[0], self.pad[1])
            ux, uy = tx - ax, ty - ay
            leg = max(math.hypot(ux, uy), 1e-6)
            ux /= leg
            uy /= leg
            s_leg = (p[0] - ax) * ux + (p[1] - ay) * uy
            s_c = max(0.0, min(leg, s_leg + self.look_ahead))
            cx, cy = ax + ux * s_c, ay + uy * s_c
            psi_path = math.atan2(v[1], v[0]) if math.hypot(v[0], v[1]) > 1.0 else yaw
            d_pad = math.hypot(p[0] - self.pad[0], p[1] - self.pad[1])
            closing = ((self.pad[0] - p[0]) * v[0] + (self.pad[1] - p[1]) * v[1]) / max(d_pad * max(V, 0.1), 1e-6)
            align = self.t_cruise > 6.0 and d_pad < self.r_back
            if align:
                # last leg: point the nose straight at the pad and level the
                # wings so the pitch-up starts from a clean, level entry
                psi_des = math.atan2(self.pad[1] - p[1], self.pad[0] - p[0])
                e_psi = wrap_pi(psi_des - psi_path)
                roll_des = max(-0.22, min(0.22, -self.k_psi * e_psi))
            else:
                psi_des = math.atan2(cy - p[1], cx - p[0])
                e_psi = wrap_pi(psi_des - psi_path)
                roll_des = max(-self.max_bank, min(self.max_bank, -self.k_psi * e_psi))
            v_eff = max(V, 9.0)
            qs = 0.5 * P.rho * v_eff * v_eff * P.S
            cl_req = max(P.CL0, min(P.CLmax, P.mass * P.g / (max(qs, 1e-3) * max(math.cos(roll_des), 0.5))))
            a_trim = (cl_req - P.CL0) / P.CLa
            pitch_trim = a_trim * smoothstep((V - 6.0) / 7.0)
            e_alt = alt_t - z
            pitch_des = pitch_trim + 0.030 * max(-10.0, min(10.0, e_alt)) - 0.020 * v[2]
            pitch_des = max(-0.22, min(0.30, pitch_des))
            R_des = quat_to_R(euler_to_quat(roll_des, pitch_des, psi_path))
        else:
            # TRANSITION_BACK / HOVER_RETURN / DESCENT: tail-sit geometric control
            if ph == "TRANSITION_BACK":
                # tail-sitter flare: the demanded thrust tilts back (up and
                # opposite to the velocity) so the body pitches nose-up from
                # wing-borne flight into the tail-sit while the speed decays
                sr = smoothstep(min(1.0, max(0.0, self.t_phase / self.t_back_ramp)))
                kv = self.k_v0 + (self.k_v1 - self.k_v0) * sr
                a_xy = -kv * v[:2] + self.kp_back * np.clip(self.pad[:2] - p[:2], -12.0, 12.0)
                h = math.hypot(a_xy[0], a_xy[1])
                amax = self.a_back0 + (self.a_back1 - self.a_back0) * sr
                if h > amax:
                    a_xy *= amax / h
                a_des = np.array([a_xy[0], a_xy[1], 0.0])
                vz_cmd = max(-0.8, min(1.5, 0.5 * (self.z_hover - z)))
                a_des[2] = 1.5 * (vz_cmd - v[2])
                F_des_w = P.mass * (a_des + np.array([0.0, 0.0, P.g]))
                b1 = F_des_w / max(float(np.linalg.norm(F_des_w)), 1e-6)
                # slew-limit the demanded thrust axis: the body pitches up at a
                # controlled rate instead of snapping to the flare attitude
                b1_prev = getattr(self, "_b1_back", None)
                if b1_prev is None or self.t_phase <= dt * 1.5:
                    b1_prev = R[:, 0]
                ang = math.acos(max(-1.0, min(1.0, float(np.dot(b1_prev, b1)))))
                max_d = self.tilt_rate_back * dt
                if ang > max_d and ang > 1e-9:
                    ax_ = np.cross(b1_prev, b1)
                    n_ = float(np.linalg.norm(ax_))
                    if n_ > 1e-9:
                        ax_ /= n_
                        b1 = b1_prev * math.cos(max_d) + np.cross(ax_, b1_prev) * math.sin(max_d)
                        b1 /= float(np.linalg.norm(b1))
                self._b1_back = b1
                R_des = R_from_axis_heading(b1, self.heading_hold)
            elif ph == "HOVER_RETURN":
                p_t = np.array([self.pad[0], self.pad[1], self.z_hover])
                a_des = self._accel_demand(p_t, np.zeros(3), p, v, 3.2, 1.2)
            else:
                p_t = np.array([self.pad[0], self.pad[1], self.z_rest + 0.012])
                a_des = self._accel_demand(p_t, np.zeros(3), p, v, 2.2, 2.0)
            F_des_w = P.mass * (a_des + np.array([0.0, 0.0, P.g]))
            R_des = R_from_axis_heading(F_des_w / max(float(np.linalg.norm(F_des_w)), 1e-6), self.heading_hold)

        # ---------------- attitude moment ----------------
        I_vec = np.array([P.Ixx, P.Iyy, P.Izz])
        if ph == "TRANSITION_BACK":
            kp_att, kd_att = self.kp_att_back, self.kd_att_back
        else:
            kp_att, kd_att = self.kp_att, self.kd_att
        M_des = I_vec * (kp_att * rot_error(R, R_des) + kd_att * (omega_des - omega))

        zero = {"de": 0.0, "dr": 0.0, "da": 0.0}
        Fa0, Ma0, aero_info = aero_body(v_b, omega, zero, P)
        q_dyn = aero_info["q_dyn"]
        M_need = M_des - Ma0

        # ---------------- control surfaces (real hinges) ----------------
        chi = max(0.0, min(1.0, (q_dyn - 25.0) / (70.0 - 25.0)))
        if cruise:
            chi = 1.0
        de = dr = da = 0.0
        Ma_surf = np.zeros(3)          # moment increment made by the moved flaps
        if chi > 0.01 and q_dyn > 1.0:
            Smat = surface_matrix(v_b, omega, P)
            try:
                sol = np.linalg.solve(Smat, chi * M_need)
                if not np.all(np.isfinite(sol)):
                    sol = np.zeros(3)
            except np.linalg.LinAlgError:
                sol = np.zeros(3)
            de = max(-P.de_max, min(P.de_max, float(sol[0])))
            dr = max(-P.de_max, min(P.de_max, float(sol[1])))
            da = max(-P.da_max, min(P.da_max, float(sol[2])))
            Ma_surf = Smat @ np.array([de, dr, da])
        M_gim = M_need - Ma_surf
        self.last_dbg = {"M_des": M_des.copy(), "Ma0": Ma0.copy(), "M_need": M_need.copy(),
                         "M_gim": M_gim.copy(), "e_R": rot_error(R, R_des), "omega_des": omega_des.copy(),
                         "omega": omega.copy(), "chi": chi}

        # ---------------- thrust magnitude ----------------
        Tmax = 0.93 * 2.0 * P.T_max_each
        adv = max(0.0, 1.0 - max(0.0, float(v_b[0])) / P.v_h)
        if cruise:
            err_v = v_target - V
            self.i_v = max(-6.0, min(6.0, self.i_v + err_v * dt))
            T = 1.0 + 1.6 * err_v + 0.8 * self.i_v
            T = max(0.0, min(Tmax, T))
            dp = dy = 0.0
        else:
            need_w = F_des_w - R @ Fa0
            need_b = R.T @ need_w
            # delivered thrust needed along the body x axis, and the static
            # (bench) command that gives it at this advance ratio
            T_eff0 = max(0.0, float(need_b[0]))
            adv_eff = max(adv, 0.12)
            gmax = math.sin(P.gimbal_max)
            if T_eff0 > 1e-3 and abs(P.x_m) > 1e-6:
                az = max(-gmax, min(gmax, M_gim[1] / (abs(P.x_m) * T_eff0)))
                ay = max(-gmax, min(gmax, -M_gim[2] / (abs(P.x_m) * T_eff0)))
                r = math.hypot(ay, az)
                if r > gmax:
                    ay *= gmax / r
                    az *= gmax / r
            else:
                ay = az = 0.0
            ax = math.sqrt(max(0.0, 1.0 - ay * ay - az * az))
            a_vec = np.array([ax, ay, az])
            T = max(0.0, min(Tmax, float(np.dot(need_b, a_vec)) / adv_eff))
            dp = math.asin(max(-1.0, min(1.0, az)))
            dy = math.atan2(ay, ax)

        # coaxial yaw by differential thrust about body x
        dT = max(-0.30 * T, min(0.30 * T, M_gim[0] / (2.0 * P.kQ)))
        T_top = 0.5 * T + dT
        T_bot = 0.5 * T - dT
        mx = max(T_top, T_bot, 1e-9)
        if mx > P.T_max_each:
            sc = P.T_max_each / mx
            T_top *= sc
            T_bot *= sc
        T_top = max(0.0, T_top)
        T_bot = max(0.0, T_bot)

        ctrl = {"dp": dp, "dy": dy, "T_top": T_top, "T_bot": T_bot,
                "de": de, "dr": dr, "da": da,
                "u_top": math.sqrt(max(0.0, T_top / P.T_max_each)),
                "u_bot": math.sqrt(max(0.0, T_bot / P.T_max_each))}

        # ---------------- telemetry ----------------
        pitch_des_t = euler_from_R(R_des)[1] if not cruise else pitch_des
        roll_des_t = euler_from_R(R_des)[0] if not cruise else roll_des
        fd = flap_deflections(de, dr)
        tele = {
            "phase": ph, "t_phase": self.t_phase, "V": V,
            "alpha_deg": math.degrees(aero_info["alpha"]),
            "beta_deg": math.degrees(aero_info["beta"]),
            "roll_deg": math.degrees(roll), "pitch_deg": math.degrees(pitch),
            "yaw_deg": math.degrees(yaw),
            "roll_des_deg": math.degrees(roll_des_t), "pitch_des_deg": math.degrees(pitch_des_t),
            "tilt_deg": math.degrees(tilt_w),
            "gp_deg": math.degrees(dp), "gy_deg": math.degrees(dy),
            "T_total": (T_top + T_bot) * adv, "T_top": T_top * adv, "T_bot": T_bot * adv,
            "T_pusher": (T_top + T_bot) * adv if cruise else 0.0,
            "u_top": math.sqrt(max(0.0, T_top / P.T_max_each)),
            "u_bot": math.sqrt(max(0.0, T_bot / P.T_max_each)),
            "de_deg": math.degrees(de), "dr_deg": math.degrees(dr), "da_deg": math.degrees(da),
            "du_deg": math.degrees(fd["UR"]), "dl_deg": math.degrees(fd["LR"]),
            "tw": (T_top + T_bot) * adv / (P.mass * P.g), "chi": chi,
            "alt": z, "x": p[0], "y": p[1],
            "vz": v[2], "vx": v[0], "vy": v[1],
        }
        self.last_info = tele
        return ctrl, tele
