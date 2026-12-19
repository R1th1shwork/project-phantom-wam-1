"""Unit tests for the WAM-1 VTOL-CR (v2 tail-sitter) aero, propulsion, controller.

    python -m unittest discover -s vtol_sim/tests -v
"""
from __future__ import annotations

import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))

from wam1_vtol import (  # noqa: E402
    Controller, Params, R_from_axis_heading, aero_body, euler_from_R, euler_to_quat,
    flap_deflections, gimbal_axis, propulsion_body, quat_to_R, surface_matrix,
    total_wrench,
)

ZERO = {"de": 0.0, "dr": 0.0, "da": 0.0}
HOVER_Q = euler_to_quat(0.0, math.pi / 2.0, 0.0)   # nose up: standing on its tail


class TestFramesAndAero(unittest.TestCase):
    def setUp(self):
        self.P = Params()

    def test_euler_quat_roundtrip(self):
        for roll, pitch, yaw in [(0.2, 0.1, -0.4), (-0.5, 0.2, 1.3), (0.0, 0.0, 0.0)]:
            q = euler_to_quat(roll, pitch, yaw)
            r2, p2, y2 = euler_from_R(quat_to_R(q))
            self.assertAlmostEqual(roll, r2, places=6)
            self.assertAlmostEqual(pitch, p2, places=6)
            self.assertAlmostEqual(yaw, y2, places=6)

    def test_wing_lift_and_drag_increase_with_alpha(self):
        P = self.P
        V = 15.0
        F0, _, i0 = aero_body(np.array([V, 0.0, 0.0]), np.zeros(3), ZERO, P)
        # positive angle of attack: flow comes from below, w < 0
        F1, _, i1 = aero_body(np.array([V, 0.0, -0.08 * V]), np.zeros(3), ZERO, P)
        self.assertGreater(i1["alpha"], i0["alpha"])
        self.assertGreater(F1[2], F0[2])
        self.assertGreater(i1["CD"], i0["CD"])

    def test_x_tail_elevator_pure_pitch(self):
        P = self.P
        vb = np.array([15.0, 0.0, 0.0])
        _, M0, _ = aero_body(vb, np.zeros(3), ZERO, P)
        _, M1, _ = aero_body(vb, np.zeros(3), {"de": 0.10, "dr": 0.0, "da": 0.0}, P)
        dM = M1 - M0
        self.assertGreater(dM[1], 0.3)          # de > 0: nose-down moment
        self.assertAlmostEqual(dM[0], 0.0, places=9)
        self.assertAlmostEqual(dM[2], 0.0, places=9)

    def test_x_tail_rudder_pure_yaw(self):
        P = self.P
        vb = np.array([15.0, 0.0, 0.0])
        _, M0, _ = aero_body(vb, np.zeros(3), ZERO, P)
        _, M1, _ = aero_body(vb, np.zeros(3), {"de": 0.0, "dr": 0.10, "da": 0.0}, P)
        dM = M1 - M0
        self.assertLess(dM[2], -0.5)            # dr > 0: nose-left moment
        self.assertAlmostEqual(dM[0], 0.0, places=9)
        self.assertAlmostEqual(dM[1], 0.0, places=9)

    def test_flaperons_roll_moment(self):
        P = self.P
        vb = np.array([15.0, 0.0, 0.0])
        _, M0, _ = aero_body(vb, np.zeros(3), ZERO, P)
        _, M1, _ = aero_body(vb, np.zeros(3), {"de": 0.0, "dr": 0.0, "da": 0.10}, P)
        dM = M1 - M0
        self.assertGreater(dM[0], 0.15)         # da > 0: left TE down, roll right
        self.assertAlmostEqual(dM[1], 0.0, places=9)
        self.assertAlmostEqual(dM[2], 0.0, places=9)

    def test_flap_mixing(self):
        fd = flap_deflections(0.2, 0.05)
        self.assertAlmostEqual(fd["UR"], 0.15)
        self.assertAlmostEqual(fd["UL"], 0.25)
        self.assertAlmostEqual(fd["LL"], -0.15)
        self.assertAlmostEqual(fd["LR"], -0.25)
        # the hinge angles must reproduce the aero moments (surface matrix)
        P = self.P
        vb = np.array([15.0, 0.0, 0.2])
        w = np.zeros(3)
        S = surface_matrix(vb, w, P)
        cmd = {"de": 0.15, "dr": -0.06, "da": 0.08}
        _, M0, _ = aero_body(vb, w, ZERO, P)
        _, M1, _ = aero_body(vb, w, cmd, P)
        lin = S @ np.array([cmd["de"], cmd["dr"], cmd["da"]])
        np.testing.assert_allclose(M1 - M0, lin, atol=1e-3)


class TestPropulsionAndGimbal(unittest.TestCase):
    def setUp(self):
        self.P = Params()

    def test_gimbal_axis_matches_joint_chain(self):
        # axis = Rz(dy) * Ry(-dp) * x  (yaw joint first, then tilt joint)
        dp, dy = 0.20, 0.10
        c, s = math.cos, math.sin
        Rz = np.array([[c(dy), -s(dy), 0], [s(dy), c(dy), 0], [0, 0, 1]])
        Ry = np.array([[c(-dp), 0, s(-dp)], [0, 1, 0], [-s(-dp), 0, c(-dp)]])
        np.testing.assert_allclose(gimbal_axis(dp, dy), Rz @ Ry @ [1, 0, 0], atol=1e-12)
        self.assertAlmostEqual(float(np.linalg.norm(gimbal_axis(dp, dy))), 1.0, places=12)
        # dp > 0 tilts the thrust toward dorsal (+z), dy > 0 toward +y
        self.assertGreater(gimbal_axis(0.2, 0.0)[2], 0.0)
        self.assertGreater(gimbal_axis(0.0, 0.2)[1], 0.0)

    def test_tail_sit_hover_thrust_has_no_moment(self):
        # In the tail-sit the rotor axis passes through the CG, so a thrust
        # along body x makes no moment; the weight balance is pure thrust.
        P = self.P
        m = P.mass
        ctrl = {"dp": 0.0, "dy": 0.0, "T_top": 0.5 * m * P.g, "T_bot": 0.5 * m * P.g,
                "de": 0.0, "dr": 0.0, "da": 0.0}
        F, M, _ = total_wrench(np.zeros(3), np.zeros(3), ctrl, P)
        np.testing.assert_allclose(F, [m * P.g, 0.0, 0.0], atol=1e-6)
        np.testing.assert_allclose(M, [0.0, 0.0, 0.0], atol=1e-9)

    def test_gimbal_tilt_gives_pitch_moment(self):
        # A rotor 0.52 m behind the CG pushing toward the dorsal side (+z)
        # pitches the nose down: M_y = |x_m| * T * sin(dp)
        P = self.P
        T = 10.0
        ctrl = {"dp": 0.2, "dy": 0.0, "T_top": 0.5 * T, "T_bot": 0.5 * T,
                "de": 0.0, "dr": 0.0, "da": 0.0}
        _, M, _ = propulsion_body(np.zeros(3), ctrl, P)
        self.assertAlmostEqual(M[1], abs(P.x_m) * T * math.sin(0.2), places=9)

    def test_coaxial_differential_torque(self):
        P = self.P
        base = {"dp": 0.0, "dy": 0.0, "de": 0.0, "dr": 0.0, "da": 0.0}
        _, M1, _ = propulsion_body(np.zeros(3), dict(base, T_top=8.0, T_bot=8.0), P)
        _, M2, _ = propulsion_body(np.zeros(3), dict(base, T_top=8.5, T_bot=7.5), P)
        self.assertAlmostEqual(M1[0], 0.0, places=9)
        self.assertAlmostEqual(M2[0], P.kQ * 1.0, places=9)

    def test_thrust_fades_with_airspeed(self):
        P = self.P
        c = {"dp": 0.0, "dy": 0.0, "T_top": 2.0, "T_bot": 2.0}
        F0, _, _ = propulsion_body(np.array([0.0, 0.0, 0.0]), c, P)
        F1, _, _ = propulsion_body(np.array([13.0, 0.0, 0.0]), c, P)
        self.assertAlmostEqual(F0[0], 4.0, places=9)
        self.assertAlmostEqual(F1[0], 2.0, places=9)


class TestController(unittest.TestCase):
    def test_tail_sit_liftoff_after_idle(self):
        P = Params()
        c = Controller(P)
        p = np.array([0.0, 0.0, P.z_rest])
        q = HOVER_Q
        z = np.zeros(3)
        for _ in range(99):
            ctrl, tele = c.step(0.01, p, z, q, z)
        self.assertEqual(tele["phase"], "IDLE")
        self.assertEqual(ctrl["T_top"] + ctrl["T_bot"], 0.0)
        for _ in range(100):
            ctrl, tele = c.step(0.01, p, z, q, z)
        self.assertEqual(tele["phase"], "TAKEOFF")
        self.assertGreater(ctrl["T_top"] + ctrl["T_bot"], 0.8 * P.mass * P.g)
        self.assertLess(ctrl["T_top"] + ctrl["T_bot"], 1.9 * P.mass * P.g)
        # body vertical: gimbal stays near neutral
        self.assertLess(abs(ctrl["dp"]), math.radians(8.0))
        self.assertLess(abs(ctrl["dy"]), math.radians(8.0))

    def test_coaxial_yaw_command_sign(self):
        """Body turned 0.2 rad left about the vertical: upper rotor slower."""
        P = Params()
        c = Controller(P)
        p = np.array([0.0, 0.0, 10.0])
        v = np.zeros(3)
        z = np.zeros(3)
        for _ in range(130):                 # IDLE (1 s) -> TAKEOFF, rotor running
            ctrl, tele = c.step(0.01, p, v, HOVER_Q, z)
        self.assertGreater(ctrl["T_top"] + ctrl["T_bot"], 1.0)
        R_des = R_from_axis_heading(np.array([0.0, 0.0, 1.0]), 0.0)
        ang = 0.2
        c_, s_ = math.cos(ang), math.sin(ang)
        Rz = np.array([[c_, -s_, 0.0], [s_, c_, 0.0], [0.0, 0.0, 1.0]])
        R = Rz @ R_des
        # rotation matrix -> quaternion (w, x, y, z)
        tr = R[0, 0] + R[1, 1] + R[2, 2]
        q_yaw = np.array([math.sqrt(max(0.0, 1.0 + tr)) / 2.0,
                          (R[2, 1] - R[1, 2]) / (4.0 * math.sqrt(max(1e-12, 1.0 + tr))),
                          (R[0, 2] - R[2, 0]) / (4.0 * math.sqrt(max(1e-12, 1.0 + tr))),
                          (R[1, 0] - R[0, 1]) / (4.0 * math.sqrt(max(1e-12, 1.0 + tr)))])
        ctrl, _ = c.step(0.01, p, v, q_yaw, z)
        self.assertGreater(ctrl["T_top"] + ctrl["T_bot"], 1.0)
        self.assertLess(ctrl["T_top"], ctrl["T_bot"])

    def test_pitch_over_starts_from_hold(self):
        P = Params()
        c = Controller(P)
        z = np.zeros(3)
        p = np.array([0.0, 0.0, c.z_hover])
        for _ in range(890):                 # IDLE -> TAKEOFF -> HOLD -> TRANSITION
            ctrl, tele = c.step(0.01, p, z, HOVER_Q, z)
        self.assertEqual(tele["phase"], "TRANSITION")
        # the scheduled body tilt (90 - pitch_des) grows to 78 deg over 9 s
        self.assertLess(tele["pitch_des_deg"], 55.0)
        self.assertGreater(tele["pitch_des_deg"], 25.0)
        # the gimbal tilts the thrust toward dorsal (+z) to push the nose down
        self.assertGreater(ctrl["dp"], 0.0)
        self.assertLess(ctrl["T_top"] + ctrl["T_bot"], 15.0)   # hand-over to the wing


if __name__ == "__main__":
    unittest.main()
