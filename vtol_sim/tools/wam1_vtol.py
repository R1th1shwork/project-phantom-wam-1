"""WAM-1 VTOL-CR: shared flight model and controller.

Used by both backends:
  * tools/sim_local.py   - stand-alone 6-DOF check on the PC (RK4)
  * tools/gz_run.py      - Gazebo Sim run (rigid body in Gazebo, forces
                           applied with ApplyLinkWrench over gz-transport)

Concept: WAM-1 v38 pusher X-tail airframe plus one coaxial counter-rotating
rotor pair (two 10x4.7 props, opposite spin) on a 2-axis thrust-vector
gimbal above the wing centre.  The gimbal points the rotor where the force
is needed: up in hover, forward in cruise.  The two rotors run at slightly
different thrust for yaw (torque reaction).  The X-tail flaps and the wing
work as a normal plane once airspeed builds up.

Frames (Gazebo ENU): x forward, y left, z up. Body x forward, y left, z up.
Everything is SI units.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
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
    Ixx: float = 0.072            # roll
    Iyy: float = 0.108            # pitch
    Izz: float = 0.180            # yaw
    # wing
    S: float = 0.1346             # m^2, with flaperons (report)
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
    Cl_da: float = 0.10           # aileron/flaperon roll authority, per rad
    # X-tail (4 fins, 0.0141 m2 each -> 0.0282 m2 effective horizontal & vertical)
    S_h: float = 0.0282
    CLa_t: float = 3.2
    downwash: float = 0.50
    S_v: float = 0.0282
    CLa_v: float = 2.6
    # positions relative to CG (m)
    x_w: float = 0.007
    z_w: float = 0.020
    x_t: float = -0.395
    z_t: float = 0.015
    x_m: float = 0.005
    z_m: float = 0.100
    x_p: float = -0.508
    z_p: float = 0.012
    # coaxial counter-rotating rotor pair
    T_max_each: float = 14.0      # N per rotor at full throttle (assumed)
    kQ: float = 0.030             # rotor torque / thrust (m), yaw by differential
    # pusher: A2212 ~1000KV, 8x6, 4S (report: 904 g static, 12.7 A)
    T_p_max: float = 8.86
    v_pitch: float = 28.0         # m/s where pusher thrust falls to zero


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


def rotor_axis(theta: float, phi: float) -> np.ndarray:
    """Rotor thrust axis in body frame. theta=0 forward, pi/2 up; phi = side tilt (left +)."""
    return np.array([math.cos(theta), -math.sin(phi) * math.sin(theta), math.cos(phi) * math.sin(theta)])


# ----------------------------------------------------------------------------
# Aerodynamics + propulsion
# ----------------------------------------------------------------------------
def aero_body(v_b: np.ndarray, omega: np.ndarray, ctrl: dict, P: Params):
    """Wing + X-tail forces and moments in body frame. Returns (F, M, info)."""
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

    # wing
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

    # X-tail: horizontal part (pitch) and vertical part (yaw/side)
    alpha_t = max(-0.6, min(0.6, alpha * (1.0 - P.downwash) + float(ctrl.get("de", 0.0))))
    F_th = q_dyn * P.S_h * P.CLa_t * alpha_t * lift_dir
    F_tv = np.array([0.0, -q_dyn * P.S_v * P.CLa_v * (beta + float(ctrl.get("dr", 0.0))), 0.0])
    r_t = np.array([P.x_t, 0.0, P.z_t])
    F += F_th + F_tv
    M += np.cross(r_t, F_th) + np.cross(r_t, F_tv)

    # flaperons/ailerons: roll moment
    M[0] += fac_r * P.Cl_da * float(ctrl.get("da", 0.0))

    info.update({"alpha": alpha, "beta": beta, "q_dyn": q_dyn, "CL": CL, "CD": CD})
    return F, M, info


def propulsion_body(v_b: np.ndarray, ctrl: dict, P: Params):
    """Coaxial thrust-vector rotor + pusher. Returns (F, M, info)."""
    F = np.zeros(3)
    M = np.zeros(3)
    theta = float(ctrl.get("theta", math.pi / 2))
    phi = float(ctrl.get("phi", 0.0))
    T_top = float(ctrl.get("T_top", 0.0))
    T_bot = float(ctrl.get("T_bot", 0.0))
    T_p = float(ctrl.get("T_p", 0.0))

    axis = rotor_axis(theta, phi)
    F_rot = (T_top + T_bot) * axis
    r_m = np.array([P.x_m, 0.0, P.z_m])
    F += F_rot
    M += np.cross(r_m, F_rot)
    M[2] += P.kQ * (T_top - T_bot)          # reaction torque of the coaxial pair

    adv = 1.0 - max(0.0, float(v_b[0])) / P.v_pitch
    F_pusher = np.array([max(0.0, adv) * T_p, 0.0, 0.0])
    r_p = np.array([P.x_p, 0.0, P.z_p])
    F += F_pusher
    M += np.cross(r_p, F_pusher)
    return F, M, {"T_rot": T_top + T_bot, "T_pusher": F_pusher[0], "axis": axis}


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
    (75.0, 0.0, 30.0),
    (120.0, 0.0, 30.0),
    (158.0, 42.0, 30.0),
    (122.0, 84.0, 30.0),
    (45.0, 84.0, 30.0),
    (4.0, 46.0, 27.0),
    (0.0, 6.0, 24.0),
]


class Controller:
    """Cascaded position / attitude controller with thrust-vector allocation."""

    def __init__(self, P: Optional[Params] = None, waypoints=None,
                 pad=(0.0, 0.0), z_ground: float = 0.070):
        self.P = P or Params()
        self.wp = list(waypoints if waypoints is not None else WAYPOINTS)
        self.pad = np.array([pad[0], pad[1], 0.0])
        self.z_ground = z_ground
        self.phase = "IDLE"
        self.t_phase = 0.0
        self.t_cruise = 0.0
        self.wp_i = 0
        self.x_ref = 0.0
        self.i_v = 0.0
        self.t_zero = None
        self.t_landed = 0.0
        self.heading_hold = 0.0
        self.log = []
        # gains
        self.kp_xy = 0.9
        self.kd_xy = 1.4
        self.kd_z = 2.4
        self.vz_up = 2.0
        self.vz_down = 1.25
        self.kp_att = 20.0
        self.kd_att = 7.5
        self.k_psi = 2.0
        self.max_bank = 0.62          # rad (35 deg)
        self.v_cruise = 17.5
        self.t_trans = 8.0
        self.t_back = 6.0
        self.wp_switch_r = 30.0
        self.r_back = 120.0            # start back-transition this far from the pad
        self.z_cruise_max_bank = 0.30
        # diagnostics
        self.last_info = {}

    # ------------------------------------------------------------------
    def _set_phase(self, phase: str):
        self.phase = phase
        self.t_phase = 0.0
        if phase == "TRANSITION":
            self.x_ref = float(self._last_p[0]) if hasattr(self, "_last_p") else 0.0
        if phase == "CRUISE":
            self.t_cruise = 0.0
            self.wp_i = 0
            self.i_v = 0.0
        if phase == "TRANSITION_BACK":
            self.heading_hold = getattr(self, "_last_yaw", 0.0)
        if phase == "LANDED":
            self.t_landed = 0.0

    def _hover_accel(self, p_t, v_t, p, v, limit_xy=3.0):
        e = p_t - p
        a = np.zeros(3)
        a[0] = self.kp_xy * max(-8.0, min(8.0, e[0])) + self.kd_xy * (v_t[0] - v[0])
        a[1] = self.kp_xy * max(-8.0, min(8.0, e[1])) + self.kd_xy * (v_t[1] - v[1])
        h = math.hypot(a[0], a[1])
        if h > limit_xy:
            a[0] *= limit_xy / h
            a[1] *= limit_xy / h
        # vertical: rate-limited climb / descent, then damp to the rate target
        vz_cmd = max(-self.vz_down, min(self.vz_up, 0.9 * e[2]))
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
        self._last_yaw = yaw
        z = float(p[2])
        self.t_phase += dt

        # ---------------- phase machine ----------------
        ph = self.phase
        if ph == "IDLE":
            if self.t_phase >= 1.0:
                self._set_phase("TAKEOFF")
        elif ph == "TAKEOFF":
            if z > 17.2 and abs(v[2]) < 1.0 and self.t_phase > 1.5:
                self._set_phase("HOLD")
        elif ph == "HOLD":
            if self.t_phase >= 2.0:
                self._set_phase("TRANSITION")
        elif ph == "TRANSITION":
            if self.t_phase >= self.t_trans:
                self._set_phase("CRUISE")
        elif ph == "CRUISE":
            self.t_cruise += dt
            # advance through waypoints that are reached or already behind us
            while self.wp_i < len(self.wp) - 1:
                tx, ty, _ = self.wp[self.wp_i]
                dx, dy = tx - p[0], ty - p[1]
                dist = math.hypot(dx, dy)
                behind = (dx * math.cos(yaw) + dy * math.sin(yaw)) < 0.0
                if dist < self.wp_switch_r or (behind and dist < 120.0):
                    self.wp_i += 1
                else:
                    break
            tx, ty, _ = self.wp[self.wp_i]
            last = self.wp_i >= len(self.wp) - 1
            if last and math.hypot(tx - p[0], ty - p[1]) < self.r_back:
                self._set_phase("TRANSITION_BACK")
            elif self.t_cruise > 70.0:
                self._set_phase("TRANSITION_BACK")
        elif ph == "TRANSITION_BACK":
            if self.t_phase >= self.t_back:
                self._set_phase("HOVER_RETURN")
        elif ph == "HOVER_RETURN":
            d_pad = math.hypot(p[0] - self.pad[0], p[1] - self.pad[1])
            if d_pad < 2.5 and math.hypot(v[0], v[1]) < 1.0 and self.t_phase > 1.5:
                self._set_phase("DESCENT")
        elif ph == "DESCENT":
            if z < 0.105 and v[2] < 0.4:
                self._set_phase("LANDED")
        elif ph == "LANDED":
            self.t_landed += dt
            if self.t_landed >= 2.0:
                self._set_phase("DONE")

        ph = self.phase

        # ---------------- defaults ----------------
        Pg = np.array([0.0, 0.0, P.g])
        ctrl = {
            "theta": math.pi / 2, "phi": 0.0,
            "T_top": 0.0, "T_bot": 0.0, "T_p": 0.0,
            "de": 0.0, "da": 0.0, "dr": 0.0,
        }
        tele = {"phase": ph, "t_phase": self.t_phase}

        if ph in ("IDLE", "LANDED", "DONE"):
            self.last_info = tele
            return ctrl, tele

        # ---------------- guidance ----------------
        cruise = ph in ("CRUISE",)
        # Wing-borne guidance (level trim, bank-to-turn) is used in cruise and
        # whenever the wing carries enough load in a transition.  Below that
        # speed the body tilts toward the force (geometric / quad style).
        if ph == "TRANSITION":
            aero_guided = V > 8.0
        elif ph == "TRANSITION_BACK":
            aero_guided = V > 10.0
        else:
            aero_guided = cruise
        psi_des = 0.0
        alt_t = z
        v_target = 0.0
        p_t = np.array([self.pad[0], self.pad[1], 20.0])
        v_t = np.zeros(3)

        if ph in ("TAKEOFF", "HOLD"):
            p_t = np.array([self.pad[0], self.pad[1], 18.0])
            v_t = np.zeros(3)
        elif ph == "TRANSITION":
            s = smoothstep(self.t_phase / self.t_trans)
            v_target = self.v_cruise * s
            alt_t = 18.0
            self.x_ref += v_target * dt
            p_t = np.array([self.x_ref, 0.0, alt_t])
            v_t = np.array([v_target, 0.0, 0.0])
            psi_des = 0.0
        elif ph == "CRUISE":
            tx, ty, tz = self.wp[self.wp_i]
            p_t = np.array([tx, ty, tz])
            alt_t = tz
            v_target = self.v_cruise
            psi_des = math.atan2(ty - p[1], tx - p[0])
        elif ph == "TRANSITION_BACK":
            s = 1.0 - smoothstep(self.t_phase / self.t_back)
            v_target = self.v_cruise * s
            alt_t = 25.0
            p_t = np.array([self.pad[0], self.pad[1], alt_t])
            h = self.heading_hold
            v_t = np.array([v_target * math.cos(h), v_target * math.sin(h), 0.0])
            psi_des = h
        elif ph == "HOVER_RETURN":
            p_t = np.array([self.pad[0], self.pad[1], 22.0])
            v_t = np.zeros(3)
            psi_des = self.heading_hold
        elif ph == "DESCENT":
            p_t = np.array([self.pad[0], self.pad[1], self.z_ground + 0.012])
            v_t = np.zeros(3)
            psi_des = self.heading_hold

        # ---------------- translational force demand ----------------
        if cruise:
            F_world_des = P.mass * Pg
        else:
            if ph == "TRANSITION":
                lim_xy = 1.5
            elif ph == "TRANSITION_BACK":
                lim_xy = 2.0
            else:
                lim_xy = 3.0
            a_des = self._hover_accel(p_t, v_t, p, v, limit_xy=lim_xy)
            F_world_des = P.mass * (a_des + Pg)
            F_world_des[2] = max(0.25 * P.mass * P.g,
                                 min(1.9 * P.mass * P.g, F_world_des[2]))

        # ---------------- attitude target ----------------
        if aero_guided:
            # Wing-borne cruise: bank-to-turn from the flight-path heading error;
            # the yaw loop keeps the nose aligned with the flight path (beta -> 0).
            if V > 8.0:
                psi_path = math.atan2(v[1], v[0])
                e_psi = wrap_pi(psi_des - psi_path)
                yaw_att = psi_path
            else:
                e_psi = wrap_pi(psi_des - yaw)
                yaw_att = psi_des
            roll_des = max(-self.max_bank, min(self.max_bank, -self.k_psi * e_psi))
            # pitch trim for wing-borne lift at the current airspeed; it fades
            # out below 5 m/s where the rotor carries the weight
            v_eff = max(V, 9.0)
            qs = 0.5 * P.rho * v_eff * v_eff * P.S
            cl_req = max(P.CL0, min(P.CLmax, P.mass * P.g / max(qs, 1e-3)))
            a_trim = (cl_req - P.CL0) / P.CLa
            pitch_trim = a_trim * smoothstep((V - 5.0) / 8.0)
            e_alt = alt_t - z
            pitch_des = pitch_trim + 0.028 * max(-12.0, min(12.0, e_alt)) - 0.025 * v[2]
            pitch_des = max(-0.25, min(0.30, pitch_des))
            q_des = euler_to_quat(roll_des, pitch_des, yaw_att)
        else:
            # Hover / transition / landing: the body itself tilts toward the
            # force it needs (like a quadcopter).  The rotor stays along body z
            # and the gimbal makes only small attitude trims.
            b3_des = F_world_des / max(float(np.linalg.norm(F_world_des)), 1e-6)
            h = np.array([math.cos(psi_des), math.sin(psi_des), 0.0])
            b1 = h - np.dot(h, b3_des) * b3_des
            n1 = float(np.linalg.norm(b1))
            if n1 < 1e-4:
                b1 = np.array([1.0, 0.0, 0.0])
            else:
                b1 = b1 / n1
            b2 = np.cross(b3_des, b1)
            R_des_geo = np.column_stack([b1, b2, b3_des])
            q_des = R_to_quat(R_des_geo)
            roll_des, pitch_des, yaw_att = euler_from_R(R_des_geo)

        R_des = quat_to_R(q_des)
        R_err = R.T @ R_des
        ang = math.acos(max(-1.0, min(1.0, (float(np.trace(R_err)) - 1.0) / 2.0)))
        if ang > 1e-6:
            axis = np.array([R_err[2, 1] - R_err[1, 2],
                             R_err[0, 2] - R_err[2, 0],
                             R_err[1, 0] - R_err[0, 1]]) / (2.0 * math.sin(ang))
            e_R = axis * ang
        else:
            e_R = np.zeros(3)
        I_vec = np.array([P.Ixx, P.Iyy, P.Izz])
        M_des = I_vec * (self.kp_att * e_R - self.kd_att * omega)


        # ---------------- pusher ----------------
        if ph in ("TRANSITION", "CRUISE", "TRANSITION_BACK"):
            if ph == "CRUISE":
                err_v = v_target - V
                self.i_v = max(-2.0, min(2.0, self.i_v + err_v * dt))
                T_p = 0.8 + 1.7 * err_v + 0.35 * self.i_v
                T_p = max(0.0, min(P.T_p_max, T_p))
            elif ph == "TRANSITION":
                s = smoothstep(self.t_phase / self.t_trans)
                T_p = 2.0 * s * s + 2.0 * (v_target - V)
                T_p = max(0.0, min(P.T_p_max, T_p))
            else:
                s = 1.0 - smoothstep(self.t_phase / self.t_back)
                T_p = 2.0 * s * s + 2.0 * (v_target - V)
                T_p = max(0.0, min(P.T_p_max, T_p))
        else:
            T_p = 0.0
        # the force prediction uses the pusher's actual static command
        Fp_pred = np.array([T_p * max(0.0, 1.0 - max(0.0, v_b[0]) / P.v_pitch), 0.0, 0.0])

        # ---------------- rotor force demand + allocation ----------------
        # Aero moment with zero surface deflection at the current state.  The
        # allocation cancels it (and the rotor's own moment) first, then adds
        # the commanded M_des on top.
        zero = {"de": 0.0, "da": 0.0, "dr": 0.0}
        Fa0, Ma0, aero_info = aero_body(v_b, omega, zero, P)
        q_dyn = aero_info["q_dyn"]
        chi = max(0.0, min(1.0, (q_dyn - 20.0) / (80.0 - 20.0)))
        r_m = np.array([P.x_m, 0.0, P.z_m])

        # Rotor force is what the wing, pusher and motion demand leave over.
        # It may not pull down; in cruise a small forward push stays on.
        F_rot_base = R.T @ F_world_des - Fa0 - Fp_pred
        F_rot_base[2] = max(0.0, F_rot_base[2])
        if cruise:
            # Wing-borne: the rotor only adds a small forward assist (speed is
            # the pusher's job) and a little vertical help if lift is short.
            t_assist = max(0.0, min(1.5, 0.4 + 0.8 * (v_target - V)))
            F_rot_base = np.array([t_assist, 0.0,
                                   min(F_rot_base[2], 0.30 * P.mass * P.g)])
        M_base = np.cross(r_m, F_rot_base)
        M_res = M_des - Ma0 - M_base
        M_gimbal = (1.0 - chi) * M_res
        M_surf = chi * M_res
        F_rot_b = F_rot_base + np.array([M_gimbal[1] / P.z_m, -M_gimbal[0] / P.z_m, 0.0])
        T_req = float(np.linalg.norm(F_rot_b))
        if T_req < 0.5:
            theta_cmd, phi_cmd, T_tot = 0.0, 0.0, 0.8
            M_gimbal = np.zeros(3)
            M_surf = M_des - Ma0
            chi = 1.0 if q_dyn > 20.0 else chi
        else:
            ax, ay, az = F_rot_b / T_req
            theta_cmd = math.atan2(math.hypot(ay, az), ax)
            phi_cmd = math.atan2(-ay, az)
            T_tot = T_req
        theta_cmd = max(0.0, min(math.radians(120.0), theta_cmd))
        phi_cmd = max(-math.radians(25.0), min(math.radians(25.0), phi_cmd))
        T_tot = max(0.0, min(0.93 * 2.0 * P.T_max_each, T_tot))


        # X-tail and flaperon surface deflections from their share of M_surf
        if q_dyn > 5.0:
            de = M_surf[1] / (abs(P.x_t) * q_dyn * P.S_h * P.CLa_t)
            da = M_surf[0] / (q_dyn * P.S * P.b * P.Cl_da)
            dr = M_surf[2] / (abs(P.x_t) * q_dyn * P.S_v * P.CLa_v)
        else:
            de = da = dr = 0.0
        de = max(-0.35, min(0.35, de))
        da = max(-0.35, min(0.35, da))
        dr = max(-0.35, min(0.35, dr))

        # yaw by differential thrust of the coaxial pair (gimbal share)
        dT = M_gimbal[2] / (2.0 * P.kQ)
        dT = max(-0.35 * T_tot, min(0.35 * T_tot, dT))
        T_top = 0.5 * T_tot + dT
        T_bot = 0.5 * T_tot - dT
        mx = max(T_top, T_bot, 1e-6)
        if mx > P.T_max_each:
            sc = P.T_max_each / mx
            T_top *= sc
            T_bot *= sc
        T_top = max(0.0, T_top)
        T_bot = max(0.0, T_bot)

        ctrl = {
            "theta": theta_cmd, "phi": phi_cmd,
            "T_top": T_top, "T_bot": T_bot, "T_p": T_p,
            "de": de, "da": da, "dr": dr,
        }

        # ---------------- telemetry ----------------
        tele = {
            "phase": ph, "t_phase": self.t_phase,
            "V": V, "alpha_deg": math.degrees(aero_info["alpha"]),
            "beta_deg": math.degrees(aero_info["beta"]),
            "roll_deg": math.degrees(roll), "pitch_deg": math.degrees(pitch),
            "yaw_deg": math.degrees(yaw),
            "roll_des_deg": math.degrees(roll_des), "pitch_des_deg": math.degrees(pitch_des),
            "psi_des_deg": math.degrees(psi_des),
            "tilt_deg": math.degrees(theta_cmd), "vector_deg": math.degrees(phi_cmd),
            "T_total": T_top + T_bot, "T_top": T_top, "T_bot": T_bot,
            "T_pusher": Fp_pred[0], "T_p_cmd": T_p,
            "u_top": math.sqrt(max(0.0, T_top / P.T_max_each)),
            "u_bot": math.sqrt(max(0.0, T_bot / P.T_max_each)),
            "u_p": max(0.0, min(1.0, T_p / P.T_p_max)),
            "de_deg": math.degrees(de), "da_deg": math.degrees(da), "dr_deg": math.degrees(dr),
            "chi": chi, "tw": (T_top + T_bot) / (P.mass * P.g),
            "alt": z, "x": p[0], "y": p[1],
            "vz": v[2], "vx": v[0], "vy": v[1],
        }
        self.last_info = tele
        return ctrl, tele
