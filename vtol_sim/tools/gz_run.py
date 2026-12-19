"""Gazebo Sim flight runner for the WAM-1 VTOL-CR (v2 tail-sitter).

Starts the Gazebo world headless (unless --no-server), then closes the loop:

    Gazebo rigid body / gravity / contact / joints  (250 Hz, 4 ms step)
        -> poses on /world/wam1_coast/dynamic_pose/info
        -> Controller (wam1_vtol.py, 100 Hz)
        -> wing + X-tail + flaperon aero, rear coaxial thrust vector
        -> applied wrench on base_link (/world/wam1_coast/wrench/persistent)
        -> joint commands: 4 X-tail flaps + 2 ailerons + gimbal yaw/tilt
           (position), 2 rotor spin rates (velocity, visual only)

Also saves the camera frames (chase camera in flight, hover camera while
the aircraft is on its tail) and a telemetry CSV.

Run inside the Gazebo environment (pixi env with gz-sim and gz-transport):
    ./pixi.exe run python <repo>/vtol_sim/tools/gz_run.py --out ... --frames ...
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import shutil
import subprocess
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from wam1_vtol import (  # noqa: E402
    Controller, Params, flap_deflections, quat_conj, quat_mul, quat_to_R,
    total_wrench,
)

WORLD_NAME = "wam1_coast"
POSE_TOPIC = f"/world/{WORLD_NAME}/dynamic_pose/info"
CAM_BASE = f"/world/{WORLD_NAME}/model/wam1_vtol/link/base_link/sensor"
CHASE_TOPIC = f"{CAM_BASE}/chase_camera/image"
HOVER_TOPIC = f"{CAM_BASE}/hover_camera/image"
WRENCH_TOPIC = f"/world/{WORLD_NAME}/wrench/persistent"
ENTITY_NAME = "wam1_vtol::base_link"
JOINT_BASE = "/model/wam1_vtol/joint/j_"
POS_JOINTS = ("flap_ur", "flap_ul", "flap_ll", "flap_lr",
              "aileron_l", "aileron_r", "gimbal_yaw", "gimbal_tilt")
VEL_JOINTS = ("rotor_up", "rotor_bot")
# camera used in each flight phase: 0 = chase (in flight), 1 = hover (tail-sit)
CAM_CHASE, CAM_HOVER = 0, 1
PHASE_CAM = {
    "IDLE": CAM_HOVER, "TAKEOFF": CAM_HOVER, "HOLD": CAM_HOVER,
    "TRANSITION": CAM_CHASE, "CRUISE": CAM_CHASE, "TRANSITION_BACK": CAM_CHASE,
    "HOVER_RETURN": CAM_HOVER, "DESCENT": CAM_HOVER,
    "LANDED": CAM_HOVER, "DONE": CAM_HOVER,
}


def joint_commands(ctrl: dict) -> dict:
    """Controller output -> the 8 joint angles and 2 rotor spin rates."""
    de, dr, da = ctrl["de"], ctrl["dr"], ctrl["da"]
    dp, dy = ctrl["dp"], ctrl["dy"]
    fd = flap_deflections(de, dr)
    u_top = float(ctrl.get("u_top", 0.0))
    u_bot = float(ctrl.get("u_bot", 0.0))
    return {
        "flap_ur": fd["UR"], "flap_ul": fd["UL"], "flap_ll": fd["LL"], "flap_lr": fd["LR"],
        "aileron_l": da, "aileron_r": -da,          # da > 0: left TE down, right TE up
        "gimbal_yaw": dy, "gimbal_tilt": -dp,      # axis = Rz(dy) * Ry(-dp) * x
        # visual spin (slowed so it reads at 10 frames/s), counter-rotating
        "rotor_up": 2.0 * math.pi * (0.35 + 1.05 * u_top),
        "rotor_bot": -2.0 * math.pi * (0.35 + 1.05 * u_bot),
    }


class Bridge:
    """Latest pose and camera frames, filled by gz-transport callbacks."""

    def __init__(self):
        self.lock = threading.Lock()
        self.pose = None          # (t_sim, p, q)
        self.pose_wall = 0.0
        self.frames = [None, None]   # chase, hover: (t_sim, w, h, fmt, bytes)
        self.frame_count = [0, 0]
        self.pose_count = 0

    def on_pose(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for ps in msg.pose:
            if ps.name in ("wam1_vtol", "wam1_vtol::base_link"):
                p = np.array([ps.position.x, ps.position.y, ps.position.z])
                q = np.array([ps.orientation.w, ps.orientation.x,
                              ps.orientation.y, ps.orientation.z])
                with self.lock:
                    self.pose = (t, p, q)
                    self.pose_wall = time.time()
                    self.pose_count += 1

    def on_chase(self, msg):
        self._on_frame(msg, CAM_CHASE)

    def on_hover(self, msg):
        self._on_frame(msg, CAM_HOVER)

    def _on_frame(self, msg, idx):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self.lock:
            self.frames[idx] = (t, int(msg.width), int(msg.height),
                                int(msg.pixel_format_type), bytes(msg.data))
            self.frame_count[idx] += 1


def quat_log(q):
    """Rotation vector of a unit quaternion (w, x, y, z)."""
    q = np.asarray(q, dtype=float)
    if q[0] < 0.0:
        q = -q
    nv = float(np.linalg.norm(q[1:]))
    if nv < 1e-12:
        return np.zeros(3)
    ang = 2.0 * math.atan2(nv, max(-1.0, min(1.0, q[0])))
    return q[1:] / nv * ang


def log_row(c, tele, t_ctrl, t_sim, p, v):
    g = lambda k, d=0.0: tele.get(k, d)
    cruise = tele["phase"] == "CRUISE"
    return {
        "t": round(t_ctrl, 3), "t_sim": round(t_sim, 3), "phase": tele["phase"],
        "x": p[0], "y": p[1], "z": p[2],
        "vx": v[0], "vy": v[1], "vz": v[2], "V": float(np.linalg.norm(v)),
        "roll_deg": g("roll_deg"), "pitch_deg": g("pitch_deg"),
        "yaw_deg": g("yaw_deg"),
        "alpha_deg": g("alpha_deg"), "beta_deg": g("beta_deg"),
        "tilt_deg": g("tilt_deg"), "gp_deg": g("gp_deg"), "gy_deg": g("gy_deg"),
        "T_total": g("T_total"), "T_top": g("T_top"), "T_bot": g("T_bot"),
        "T_pusher": g("T_pusher"),
        "u_top": g("u_top"), "u_bot": g("u_bot"),
        "de_deg": g("de_deg"), "dr_deg": g("dr_deg"), "da_deg": g("da_deg"),
        "du_deg": g("du_deg"), "dl_deg": g("dl_deg"),
        "tw": g("tw"), "chi": g("chi"),
        "x_des": float(c.wp[c.wp_i][0]) if cruise else float("nan"),
        "y_des": float(c.wp[c.wp_i][1]) if cruise else float("nan"),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default=os.path.join(HERE, "..", "gazebo", "worlds",
                                                    "wam1_coast.sdf"))
    ap.add_argument("--models", default=os.path.join(HERE, "..", "gazebo", "models"))
    ap.add_argument("--out", default=os.path.join(HERE, "..", "media", "gz_run.csv"))
    ap.add_argument("--frames", default=os.path.join(HERE, "..", "media", "frames"))
    ap.add_argument("--log", default=None)
    ap.add_argument("--max-t", type=float, default=110.0)
    ap.add_argument("--after-done", type=float, default=2.0)
    ap.add_argument("--wall-max", type=float, default=2400.0)
    ap.add_argument("--no-server", action="store_true")
    ap.add_argument("--keep-server", action="store_true")
    ap.add_argument("--no-frames", action="store_true")
    args = ap.parse_args()

    from gz.transport import Node
    from gz.msgs import double_pb2, entity_pb2, entity_wrench_pb2, image_pb2, pose_v_pb2

    world = os.path.abspath(args.world)
    models = os.path.abspath(args.models)
    out_csv = os.path.abspath(args.out)
    frames_dir = os.path.abspath(args.frames)
    log_path = os.path.abspath(args.log) if args.log else out_csv + ".log"
    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    os.makedirs(os.path.dirname(log_path), exist_ok=True)
    if not args.no_frames:
        os.makedirs(frames_dir, exist_ok=True)
        for f in os.listdir(frames_dir):
            if f.startswith("frame_") or f == "frames.csv":
                os.remove(os.path.join(frames_dir, f))

    server = None
    if not args.no_server:
        env = os.environ.copy()
        prev = env.get("GZ_SIM_RESOURCE_PATH", "")
        env["GZ_SIM_RESOURCE_PATH"] = models + (os.pathsep + prev if prev else "")
        gz_exe = shutil.which("gz")
        if not gz_exe:
            raise SystemExit("gz not found on PATH; run inside the pixi env")
        logf = open(log_path, "w", encoding="utf-8", errors="replace")
        server = subprocess.Popen([gz_exe, "sim", "-v", "3", "-s", "-r", world],
                                  env=env, stdout=logf, stderr=subprocess.STDOUT)
        print(f"started gz sim pid {server.pid}; log {log_path}", flush=True)

    bridge = Bridge()
    node = Node()
    ok1 = node.subscribe(pose_v_pb2.Pose_V, POSE_TOPIC, bridge.on_pose)
    ok2 = node.subscribe(image_pb2.Image, CHASE_TOPIC, bridge.on_chase)
    ok3 = node.subscribe(image_pb2.Image, HOVER_TOPIC, bridge.on_hover)
    pub = node.advertise(WRENCH_TOPIC, entity_wrench_pb2.EntityWrench)
    pubs = {}
    for j in POS_JOINTS:
        pubs[j] = node.advertise(f"{JOINT_BASE}/{j}/cmd_pos", double_pb2.Double)
    for j in VEL_JOINTS:
        pubs[j] = node.advertise(f"{JOINT_BASE}/{j}/cmd_vel", double_pb2.Double)
    print(f"subscribe pose={ok1} chase={ok2} hover={ok3}", flush=True)

    def send_wrench(w):
        msg = entity_wrench_pb2.EntityWrench()
        msg.entity.name = ENTITY_NAME
        msg.entity.type = entity_pb2.Entity.LINK
        msg.wrench.force.x = float(w[0])
        msg.wrench.force.y = float(w[1])
        msg.wrench.force.z = float(w[2])
        msg.wrench.torque.x = float(w[3])
        msg.wrench.torque.y = float(w[4])
        msg.wrench.torque.z = float(w[5])
        pub.publish(msg)

    def send_joints(cmds):
        for j, val in cmds.items():
            m = double_pb2.Double()
            m.data = float(val)
            pubs[j].publish(m)

    # --- wait for the server (startup takes ~40 s: render engine init) ---
    t_wait = time.time()
    while time.time() - t_wait < 180.0:
        if server is not None and server.poll() is not None:
            raise SystemExit(f"gz sim exited with code {server.returncode}; see {log_path}")
        if bridge.pose is not None and bridge.pose_count > 5:
            break
        time.sleep(0.25)
    if bridge.pose is None:
        raise SystemExit("no pose received from Gazebo")
    print(f"connected: sim time {bridge.pose[0]:.2f} s, "
          f"spawn z {bridge.pose[1][2]:.3f} m, "
          f"camera frames chase {bridge.frame_count[0]} hover {bridge.frame_count[1]}",
          flush=True)

    P = Params()
    c = Controller(P)
    t_ctrl = 0.0
    t_zero = None
    applied = np.zeros(6)
    rows = []
    frames_meta = []
    frame_i = 0
    last_frame_t = [-1.0, -1.0]
    t_prev = None
    p_prev = q_prev = None
    next_log = 0.0
    next_print = 0.0
    t_done = None
    t_wall0 = time.time()
    frame_warned = False

    def save_latest_frame(t_now, cam_idx):
        nonlocal frame_i, frame_warned
        if args.no_frames:
            return
        with bridge.lock:
            fr = bridge.frames[cam_idx]
        if fr is None:
            return
        t_f, w, h, fmt, data = fr
        if t_f <= last_frame_t[cam_idx] or len(data) < w * h * 3 or fmt != 3:
            if fmt != 3 and not frame_warned:
                print(f"warning: camera pixel format {fmt}", flush=True)
                frame_warned = True
            return
        last_frame_t[cam_idx] = t_f
        from PIL import Image
        fn = f"frame_{frame_i:05d}.jpg"
        img = Image.frombytes("RGB", (w, h), data[:w * h * 3])
        img.save(os.path.join(frames_dir, fn), quality=88)
        frames_meta.append((frame_i, round(t_now, 3), round(t_f, 3), fn,
                            "chase" if cam_idx == CAM_CHASE else "hover"))
        frame_i += 1

    status = "timeout"
    try:
        while t_ctrl < args.max_t:
            with bridge.lock:
                pose = bridge.pose
                pose_wall = bridge.pose_wall
            if pose is None:
                time.sleep(0.002)
                continue
            t_sim, p, q = pose
            if t_prev is None:
                t_prev, p_prev, q_prev = t_sim, p.copy(), q.copy()
                time.sleep(0.02)
                continue
            dts = t_sim - t_prev
            if dts < 1e-4:
                if time.time() - pose_wall > 8.0:
                    status = "pose stream stalled"
                    break
                time.sleep(0.001)
                continue
            if dts > 0.15:
                # stall guard: re-anchor, skip this gap
                t_prev, p_prev, q_prev = t_sim, p.copy(), q.copy()
                continue
            v = (p - p_prev) / dts
            omega = quat_log(quat_mul(quat_conj(q_prev), q)) / dts
            t_prev, p_prev, q_prev = t_sim, p.copy(), q.copy()
            if t_zero is None:
                t_zero = t_sim
            t_ctrl = t_sim - t_zero

            ctrl, tele = c.step(dts, p, v, q, omega)
            R = quat_to_R(q)
            F_b, M_b, _ = total_wrench(R.T @ v, omega, ctrl, P)
            W = np.concatenate([R @ F_b, R @ M_b])
            send_wrench(W - applied)
            applied = W
            send_joints(joint_commands(ctrl))

            if t_ctrl >= next_log - 1e-9:
                next_log += 0.05
                rows.append(log_row(c, tele, t_ctrl, t_sim, p, v))
            save_latest_frame(t_ctrl, PHASE_CAM.get(tele["phase"], CAM_CHASE))
            if tele["phase"] == "DONE":
                if t_done is None:
                    t_done = t_ctrl
                elif t_ctrl - t_done >= args.after_done:
                    status = "done"
                    break
            if t_ctrl - next_print >= 10.0:
                next_print += 10.0
                print(f"  t={t_ctrl:5.1f}s {tele['phase']:15s} x={p[0]:6.1f} "
                      f"y={p[1]:6.1f} z={p[2]:5.1f} V={float(np.linalg.norm(v)):4.1f} "
                      f"(wall {time.time()-t_wall0:5.0f}s)", flush=True)
            if time.time() - t_wall0 > args.wall_max:
                status = "wall timeout"
                break
    finally:
        # remove the persistent wrench so the aircraft does not keep flying
        for _ in range(3):
            send_wrench(-applied)
            applied = np.zeros(6)
            if rows:
                save_latest_frame(t_ctrl, PHASE_CAM.get(c.phase, CAM_CHASE))
            time.sleep(0.05)

    wall = time.time() - t_wall0
    # --- outputs ---
    if rows:
        with open(out_csv, "w", newline="", encoding="utf-8") as f:
            wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            wr.writeheader()
            wr.writerows(rows)
    if frames_meta and not args.no_frames:
        with open(os.path.join(frames_dir, "frames.csv"), "w", newline="",
                  encoding="utf-8") as f:
            wr = csv.writer(f)
            wr.writerow(["idx", "t_ctrl", "t_sim", "file", "camera"])
            wr.writerows(frames_meta)

    if rows:
        min_z = min(float(r["z"]) for r in rows if r["t"] > 2.0)
        max_speed = max(float(r["V"]) for r in rows if r["t"] > 2.0)
    phases = []
    for r in rows:
        if not phases or phases[-1][0] != r["phase"]:
            phases.append((r["phase"], r["t"]))
    print(f"gazebo run: {len(rows)} rows, {len(frames_meta)} frames, "
          f"t_done={t_done}, final phase {c.phase}, wall {wall:.1f}s, status {status}",
          flush=True)
    print(f"max speed {max_speed:.2f} m/s, min z {min_z:.3f} m", flush=True)
    print("phase timeline: " + " -> ".join(f"{n}@{t:.1f}s" for n, t in phases), flush=True)
    cruise = [r for r in rows if r["phase"] == "CRUISE"]
    if cruise:
        print(f"cruise: mean V {np.mean([r['V'] for r in cruise]):.2f} m/s, "
              f"alt {min(r['z'] for r in cruise):.1f}..{max(r['z'] for r in cruise):.1f} m, "
              f"max |roll| {max(abs(r['roll_deg']) for r in cruise):.1f} deg, "
              f"mean |pitch| {np.mean([abs(r['pitch_deg']) for r in cruise]):.1f} deg, "
              f"mean T {np.mean([r['T_total'] for r in cruise]):.2f} N, "
              f"max |de| {max(abs(r['de_deg']) for r in cruise):.1f} deg, "
              f"max |da| {max(abs(r['da_deg']) for r in cruise):.1f} deg", flush=True)
    if rows:
        print(f"final: x {rows[-1]['x']:.2f} y {rows[-1]['y']:.2f} z {rows[-1]['z']:.3f} m, "
              f"xy distance to pad {math.hypot(rows[-1]['x'], rows[-1]['y']):.2f} m", flush=True)
        print(f"csv: {out_csv}", flush=True)

    ok = status == "done" and c.phase == "DONE"
    print("RESULT:", "PASS" if ok else "FAIL", flush=True)

    if server is not None and not args.keep_server:
        subprocess.run(["taskkill", "/F", "/T", "/PID", str(server.pid)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
