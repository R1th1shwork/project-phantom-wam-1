"""Stand-alone 6-DOF check of the WAM-1 VTOL-CR controller (no Gazebo needed).

The same model and controller in wam1_vtol.py are used by the Gazebo runner.
Physics: RK4 at 400 Hz; controller at 100 Hz.

Run from the repo root:
    python vtol_sim/tools/sim_local.py [--out vtol_sim/media/local_run.csv]
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from wam1_vtol import (Controller, Params, quat_mul, quat_to_R, total_wrench)  # noqa: E402

Z_GROUND = 0.070       # base_link height when the belly rests on the ground
Z_SPAWN = 0.12


def deriv(state, ctrl, P):
    p, v, q, w = state
    R = quat_to_R(q)
    v_b = R.T @ v
    F_b, M_b, _ = total_wrench(v_b, w, ctrl, P)
    F_w = R @ F_b
    M_w = R @ M_b
    a = F_w / P.mass + np.array([0.0, 0.0, -P.g])
    I = np.diag([P.Ixx, P.Iyy, P.Izz])
    wdot = np.linalg.solve(I, M_b - np.cross(w, I @ w))
    qw, qx, qy, qz = q
    qdot = 0.5 * np.array([
        -qx * w[0] - qy * w[1] - qz * w[2],
        qw * w[0] + qy * w[2] - qz * w[1],
        qw * w[1] - qx * w[2] + qz * w[0],
        qw * w[2] + qx * w[1] - qy * w[0],
    ])
    return np.array([v, a, qdot, wdot], dtype=object)


def rk4(state, ctrl, P, h):
    k1 = deriv(state, ctrl, P)
    s2 = [state[i] + 0.5 * h * k1[i] for i in range(4)]
    k2 = deriv(s2, ctrl, P)
    s3 = [state[i] + 0.5 * h * k2[i] for i in range(4)]
    k3 = deriv(s3, ctrl, P)
    s4 = [state[i] + h * k3[i] for i in range(4)]
    k4 = deriv(s4, ctrl, P)
    out = []
    for i in range(4):
        out.append(state[i] + (h / 6.0) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]))
    out[2] = out[2] / np.linalg.norm(out[2])
    return out


def run(out_csv=None, t_max=110.0, verbose=True):
    P = Params()
    c = Controller(P, z_ground=Z_GROUND)
    p = np.array([0.0, 0.0, Z_SPAWN])
    v = np.zeros(3)
    q = np.array([1.0, 0.0, 0.0, 0.0])
    w = np.zeros(3)
    state = [p, v, q, w]
    dt_ctrl = 0.01
    dt_phys = 0.005
    n_sub = int(round(dt_ctrl / dt_phys))
    rows = []
    t = 0.0
    ctrl, tele = c.step(dt_ctrl, p, v, q, w)  # first call sets time base
    # small reset so IDLE starts at t=0
    c.t_phase = 0.0
    next_log = 0.0
    min_z = 99.0
    max_speed = 0.0
    t_done = None
    t0 = time.time()

    while t < t_max:
        ctrl, tele = c.step(dt_ctrl, state[0], state[1], state[2], state[3])
        t += dt_ctrl
        for _ in range(n_sub):
            state = rk4(state, ctrl, P, dt_phys)
            # simple ground contact: stop at belly
            if state[0][2] < Z_GROUND:
                state[0][2] = Z_GROUND
                if state[1][2] < 0:
                    state[1][2] = 0.0
                state[1][0] *= 0.85
                state[1][1] *= 0.85
                state[3] *= 0.85
        p, v, q, w = state
        min_z = min(min_z, float(p[2]))
        V = float(np.linalg.norm(v))
        max_speed = max(max_speed, V)
        if t >= next_log:
            next_log += 0.05
            R = quat_to_R(q)
            g = lambda k, d=0.0: tele.get(k, d)
            rows.append({
                "t": round(t, 3), "phase": tele["phase"],
                "x": p[0], "y": p[1], "z": p[2],
                "vx": v[0], "vy": v[1], "vz": v[2], "V": V,
                "roll_deg": g("roll_deg"), "pitch_deg": g("pitch_deg"),
                "yaw_deg": g("yaw_deg"),
                "alpha_deg": g("alpha_deg"), "beta_deg": g("beta_deg"),
                "tilt_deg": g("tilt_deg"), "vector_deg": g("vector_deg"),
                "T_total": g("T_total"), "T_pusher": g("T_pusher"),
                "u_top": g("u_top"), "u_bot": g("u_bot"), "u_p": g("u_p"),
                "de_deg": g("de_deg"), "da_deg": g("da_deg"), "dr_deg": g("dr_deg"),
                "tw": g("tw"), "chi": g("chi"),
                "x_des": float(c.wp[c.wp_i][0]) if tele["phase"] == "CRUISE" else float("nan"),
                "y_des": float(c.wp[c.wp_i][1]) if tele["phase"] == "CRUISE" else float("nan"),
            })
        if tele["phase"] == "DONE":
            t_done = t
            break

    if verbose:
        print(f"local 6-DOF run: {len(rows)} rows, t_done={t_done}, wall {time.time()-t0:.1f}s")
        print(f"max speed {max_speed:.2f} m/s, min z {min_z:.3f} m, final phase {c.phase}")
        phases = []
        for r in rows:
            if not phases or phases[-1][0] != r["phase"]:
                phases.append((r["phase"], r["t"]))
        print("phase timeline:", " -> ".join(f"{n}@{t:.1f}s" for n, t in phases))
        hover = [r for r in rows if r["phase"] == "DESCENT"]
        cruise = [r for r in rows if r["phase"] == "CRUISE"]
        if cruise:
            print(f"cruise: mean V {np.mean([r['V'] for r in cruise]):.2f} m/s, "
                  f"alt {min(r['z'] for r in cruise):.1f}..{max(r['z'] for r in cruise):.1f} m, "
                  f"max |roll| {max(abs(r['roll_deg']) for r in cruise):.1f} deg, "
                  f"mean |pitch| {np.mean([abs(r['pitch_deg']) for r in cruise]):.1f} deg, "
                  f"mean T pusher {np.mean([r['T_pusher'] for r in cruise]):.2f} N, "
                  f"mean T rotor {np.mean([r['T_total'] for r in cruise]):.2f} N")
        if hover:
            print(f"descent: max |vz| {max(abs(r['vz']) for r in hover):.2f} m/s, "
                  f"final z {rows[-1]['z']:.3f} m, final xy ({rows[-1]['x']:.2f}, {rows[-1]['y']:.2f})")

    if out_csv:
        os.makedirs(os.path.dirname(os.path.abspath(out_csv)), exist_ok=True)
        with open(out_csv, "w", newline="", encoding="utf-8") as f:
            wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            wr.writeheader()
            wr.writerows(rows)
        if verbose:
            print("csv:", out_csv)
    return dict(rows=rows, t_done=t_done, max_speed=max_speed, min_z=min_z,
                controller=c, final=rows[-1] if rows else None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "..", "media", "local_run.csv"))
    ap.add_argument("--tmax", type=float, default=110.0)
    args = ap.parse_args()
    res = run(args.out, args.tmax)
    ok = res["t_done"] is not None and res["controller"].phase == "DONE"
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
