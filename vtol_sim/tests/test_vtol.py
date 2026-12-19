"""Unit tests for the WAM-1 VTOL-CR aero, propulsion, controller math.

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
    Controller, Params, aero_body, euler_from_R, euler_to_quat, propulsion_body,
    quat_to_R, rotor_axis, total_wrench,
)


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
        zero = {"de": 0.0, "da": 0.0, "dr": 0.0}
        ctrl = dict(zero)
        V = 15.0
        F0, _, i0 = aero_body(np.array([V, 0.0, 0.0]), np.zeros(3), ctrl, P)
        # positive angle of attack: flow comes from below, w < 0
        F1, _, i1 = aero_body(np.array([V, 0.0, -0.08 * V]), np.zeros(3), ctrl, P)
        self.assertGreater(i1["alpha"], i0["alpha"])
        self.assertGreater(F1[2], F0[2])
        self.assertGreater(i1["CD"], i0["CD"])

    def test_symmetric_roll_moment_from_aileron(self):
        P = self.P
        V = 15.0
        vb = np.array([V, 0.0, 0.0])
        _, M0, _ = aero_body(vb, np.zeros(3), {"de": 0.0, "da": 0.0, "dr": 0.0}, P)
        _, M1, _ = aero_body(vb, np.zeros(3), {"de": 0.0, "da": 0.15, "dr": 0.0}, P)
        self.assertAlmostEqual(M0[0], 0.0, places=9)
        self.assertGreater(M1[0], 0.2)


class TestPropulsion(unittest.TestCase):
    def setUp(self):
        self.P = Params()

    def test_rotor_axis_up_and_side_vector(self):
        a = rotor_axis(math.pi / 2, 0.0)
        np.testing.assert_allclose(a, [0.0, 0.0, 1.0], atol=1e-9)
        a2 = rotor_axis(math.pi / 2, 0.2)
        self.assertLess(a2[1], 0.0)          # +phi pushes to the right (-y)
        self.assertAlmostEqual(float(np.linalg.norm(a2)), 1.0, places=9)

    def test_hover_thrust_balances_weight(self):
        P = self.P
        m = P.mass
        ctrl = {"theta": math.pi / 2, "phi": 0.0,
                "T_top": 0.5 * m * P.g, "T_bot": 0.5 * m * P.g,
                "T_p": 0.0, "de": 0.0, "da": 0.0, "dr": 0.0}
        F, M, _ = total_wrench(np.zeros(3), np.zeros(3), ctrl, P)
        np.testing.assert_allclose(F, [0.0, 0.0, m * P.g], atol=1e-6)
        # torque about pitch from a rotor 5 mm ahead of the CG and 100 mm up
        self.assertAlmostEqual(M[1], -P.x_m * m * P.g, places=6)

    def test_coaxial_differential_yaw_torque(self):
        P = self.P
        base = {"theta": math.pi / 2, "phi": 0.0, "T_p": 0.0}
        _, M1, _ = propulsion_body(np.zeros(3), dict(base, T_top=8.0, T_bot=8.0), P)
        _, M2, _ = propulsion_body(np.zeros(3), dict(base, T_top=8.5, T_bot=7.5), P)
        self.assertAlmostEqual(M1[2], 0.0, places=9)
        self.assertAlmostEqual(M2[2], P.kQ * 1.0, places=9)

    def test_pusher_fades_with_airspeed(self):
        P = self.P
        c = {"theta": math.pi / 2, "phi": 0.0, "T_top": 0.0, "T_bot": 0.0, "T_p": 4.0}
        F0, _, _ = propulsion_body(np.array([0.0, 0.0, 0.0]), c, P)
        F1, _, _ = propulsion_body(np.array([14.0, 0.0, 0.0]), c, P)
        self.assertAlmostEqual(F0[0], 4.0, places=9)
        self.assertAlmostEqual(F1[0], 2.0, places=9)


class TestController(unittest.TestCase):
    def test_takeoff_lifts_after_idle(self):
        P = Params()
        c = Controller(P, z_ground=0.07)
        p = np.array([0.0, 0.0, 0.07])
        q = np.array([1.0, 0.0, 0.0, 0.0])
        z = np.zeros(3)
        # IDLE for one second
        for _ in range(99):
            ctrl, tele = c.step(0.01, p, z, q, z)
        self.assertEqual(tele["phase"], "IDLE")
        self.assertEqual(ctrl["T_top"] + ctrl["T_bot"], 0.0)
        # one more second -> TAKEOFF with roughly weight-supporting thrust
        for _ in range(100):
            ctrl, tele = c.step(0.01, p, z, q, z)
        self.assertEqual(tele["phase"], "TAKEOFF")
        self.assertGreater(ctrl["T_top"] + ctrl["T_bot"], 0.8 * P.mass * P.g)
        self.assertLess(ctrl["T_top"] + ctrl["T_bot"], 1.9 * P.mass * P.g)
        # rotor points almost straight up with side vector near zero
        self.assertGreater(ctrl["theta"], math.radians(80))
        self.assertLess(abs(ctrl["phi"]), math.radians(10))

    def test_coaxial_yaw_command_sign(self):
        """A nose-left error must slow the upper rotor (CCW) and speed the lower one."""
        P = Params()
        c = Controller(P, z_ground=0.07)
        p = np.array([0.0, 0.0, 10.0])
        v = np.zeros(3)
        q0 = np.array([1.0, 0.0, 0.0, 0.0])
        z = np.zeros(3)
        for _ in range(130):                 # IDLE (1 s) -> TAKEOFF, rotor running
            ctrl, tele = c.step(0.01, p, v, q0, z)
        self.assertGreater(ctrl["T_top"] + ctrl["T_bot"], 1.0)
        q_yaw = euler_to_quat(0.0, 0.0, 0.2)   # nose is 11 deg left of target
        ctrl, _ = c.step(0.01, p, v, q_yaw, z)
        self.assertGreater(ctrl["T_top"] + ctrl["T_bot"], 1.0)
        self.assertLess(ctrl["T_top"], ctrl["T_bot"])


if __name__ == "__main__":
    unittest.main()
