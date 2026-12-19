"""Build the Gazebo meshes for the WAM-1 VTOL-CR (tail-sitter, v2) from v38 STLs.

Source: the v38 assembly parts exported in ``assembly_v36/`` plus the six
v38 flaperon parts in ``parts/`` (Flaperon1..3 L/R, the trailing-edge control
surfaces of the v38 wing).

Frames
------
Source STL (mm): x = span, y = length (nose at y = -189, tail at y = -950),
z = up.  Forward is +y.
Gazebo (m): x = forward, y = left, z = up.  Origin = CG at y = -465 mm,
z = 25 mm (the CG position from the 13 Dec simulation report, build C).

Moving parts are written in their own *hinge frame*: the mesh origin is the
hinge point and the rotating part is written with the axis reported in
mesh_report.json.  Static hull parts stay in the body frame.

Run from the repo root:
    python vtol_sim/tools/build_meshes.py
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
SRC = os.path.join(REPO, "assembly_v36")
OUT = os.path.join(REPO, "vtol_sim", "gazebo", "models", "wam1_vtol", "meshes")

Y_CG_MM = -465.0
Z_CG_MM = 25.0


def to_gazebo(mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    v = np.asarray(mesh.vertices, dtype=np.float64).copy()
    x = (v[:, 1] - Y_CG_MM) / 1000.0
    y = -v[:, 0] / 1000.0
    z = (v[:, 2] - Z_CG_MM) / 1000.0
    out = mesh.copy()
    out.vertices = np.column_stack([x, y, z])
    return out


def load(rel: str) -> trimesh.Trimesh:
    path = rel if os.path.isabs(rel) else os.path.join(REPO, rel)
    if not os.path.exists(path):
        path = os.path.join(SRC, rel)
    if not os.path.exists(path):
        raise FileNotFoundError(rel)
    return to_gazebo(trimesh.load(path, force="mesh"))


def raw(rel: str) -> trimesh.Trimesh:
    """Raw STL in millimetres, STL frame (x span, y length, z up)."""
    path = rel if os.path.isabs(rel) else os.path.join(REPO, rel)
    if not os.path.exists(path):
        path = os.path.join(SRC, rel)
    if not os.path.exists(path):
        raise FileNotFoundError(rel)
    return trimesh.load(path, force="mesh")


def stl_point(p) -> np.ndarray:
    """One STL point (mm) -> Gazebo body frame (m)."""
    return np.array([(p[1] - Y_CG_MM) / 1000.0, -p[0] / 1000.0, (p[2] - Z_CG_MM) / 1000.0])


def simplify(mesh: trimesh.Trimesh, target_faces: int) -> trimesh.Trimesh:
    if len(mesh.faces) <= target_faces:
        return mesh
    try:
        out = mesh.simplify_quadric_decimation(face_count=target_faces)
        if len(out.faces) > 100:
            return out
    except Exception as exc:  # pragma: no cover - falls back to full mesh
        print(f"  simplify skipped: {exc}")
    return mesh


def save(name: str, mesh: trimesh.Trimesh) -> dict:
    mesh.export(os.path.join(OUT, name + ".stl"))
    lo, hi = mesh.bounds
    info = {
        "file": name + ".stl",
        "faces_out": int(len(mesh.faces)),
        "size_kb": round(os.path.getsize(os.path.join(OUT, name + ".stl")) / 1024.0, 1),
        "min_m": [round(float(x), 4) for x in lo],
        "max_m": [round(float(x), 4) for x in hi],
    }
    print(f"{name:12s} faces {len(mesh.faces):6d}  "
          f"x[{lo[0]:+.3f},{hi[0]:+.3f}] y[{lo[1]:+.3f},{hi[1]:+.3f}] z[{lo[2]:+.3f},{hi[2]:+.3f}]  "
          f"{info['size_kb']} kB")
    return info


def group(name: str, files: list[str], target_faces: int) -> trimesh.Trimesh:
    parts = [load(f) for f in files]
    mesh = trimesh.util.concatenate(parts)
    raw = len(mesh.faces)
    mesh = simplify(mesh, target_faces)
    print(f"  {name}: {raw} -> {len(mesh.faces)} faces from {len(files)} STL parts")
    return mesh


def box(extents, center=(0, 0, 0), rot_y=0.0, rot_x=0.0, rot_z=0.0) -> trimesh.Trimesh:
    m = trimesh.creation.box(extents=extents)
    if rot_x:
        m.apply_transform(trimesh.transformations.rotation_matrix(rot_x, [1, 0, 0]))
    if rot_y:
        m.apply_transform(trimesh.transformations.rotation_matrix(rot_y, [0, 1, 0]))
    if rot_z:
        m.apply_transform(trimesh.transformations.rotation_matrix(rot_z, [0, 0, 1]))
    m.apply_translation(center)
    return m


def cyl_x(radius, x0, x1, y=0.0, z=0.0, sections=20) -> trimesh.Trimesh:
    """Cylinder along the body x axis (the rotor / gimbal axis)."""
    m = trimesh.creation.cylinder(radius=radius, height=abs(x1 - x0), sections=sections)
    m.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, [0, 1, 0]))
    m.apply_translation([(x0 + x1) / 2.0, y, z])
    return m


# ---------------------------------------------------------------------------
# Control surfaces: real hinge points and axes computed from the v38 STLs
# ---------------------------------------------------------------------------
def tail_flap(code: str) -> tuple[trimesh.Trimesh, dict]:
    """One X-tail flap (UR, UL, LL, LR) in its hinge frame (hinge at origin)."""
    f = raw(f"_all/Flap_{code}_v36.stl")
    v = np.asarray(f.vertices)
    # hinge plane is the forward edge of the flap (STL y = -910)
    x_lo, x_hi = v[:, 0].min(), v[:, 0].max()
    z_lo, z_hi = v[:, 2].min(), v[:, 2].max()
    upper = code[0] == "U"
    z_root = z_lo if upper else z_hi      # near the tail hub
    z_tip = z_hi if upper else z_lo
    x_root = min((x_lo, x_hi), key=abs)   # hinge end near the tail hub
    x_tip = max((x_lo, x_hi), key=abs)    # hinge end at the fin tip
    a_stl = np.array([x_root, -910.0, z_root])
    b_stl = np.array([x_tip, -910.0, z_tip])
    H = 0.5 * (stl_point(a_stl) + stl_point(b_stl))
    da = stl_point(b_stl) - stl_point(a_stl)
    axis = da / np.linalg.norm(da)
    m = to_gazebo(f)
    m.vertices = np.asarray(m.vertices) - H
    normal = np.array([0.0, H[1], H[2]])
    normal = normal / np.linalg.norm(normal)
    if float(np.dot(axis, normal)) < 0.0:
        axis = -axis                 # hinge axis always points outward (radial)
    info = {
        "hinge_m": [round(float(x), 4) for x in H],
        "axis": [round(float(x), 4) for x in axis],
        "normal": [round(float(x), 4) for x in normal],
        "span_m": round(float(np.linalg.norm(da)), 4),
        "faces_src": int(len(f.faces)),
    }
    return m, info


def flaperon(side: str) -> tuple[trimesh.Trimesh, dict]:
    """Wing flaperon (three printed parts per side) in its hinge frame."""
    files = [f"parts/Flaperon{i}{side}.stl" for i in (1, 2, 3)]
    f = trimesh.util.concatenate([raw(p) for p in files])
    v = np.asarray(f.vertices)
    # forward edge of the flaperons sits at STL y = -536; the control horn
    # (z below 30 mm) near the inboard end is ignored for the hinge fit.
    sel = v[(v[:, 1] > -537.5) & (v[:, 2] > 30.0)]
    A = np.column_stack([sel[:, 0], np.ones(len(sel))])
    a, b = np.linalg.lstsq(A, sel[:, 2], rcond=None)[0]        # z = a*x_stl + b
    x_mid = 0.5 * (v[:, 0].min() + v[:, 0].max())
    mid_stl = np.array([x_mid, -536.0, a * x_mid + b])
    H = stl_point(mid_stl)
    axis = np.array([0.0, -1.0, float(a)])
    axis = axis / np.linalg.norm(axis)
    m = to_gazebo(f)
    m.vertices = np.asarray(m.vertices) - H
    info = {
        "hinge_m": [round(float(x), 4) for x in H],
        "axis": [round(float(x), 4) for x in axis],
        "slope_dz_dy": round(float(a), 4),
        "files": files,
        "faces_src": int(len(f.faces)),
    }
    return m, info


# ---------------------------------------------------------------------------
# New parts (simulation only, not in v38): rear gimbal, coaxial rotors, legs
# ---------------------------------------------------------------------------
P_GIMBAL = np.array([-0.480, 0.0, 0.0])     # gimbal pivot on the tail cone
X_ROTOR_UP = -0.505                         # upper rotor disc plane
X_ROTOR_LO = -0.535                         # lower rotor disc plane
X_LEG_TIP = -0.565                          # landing peg tip (rest height 0.565 m)
LEG_YZ = [(0.132, 0.120), (-0.132, 0.120), (-0.132, -0.120), (0.132, -0.120)]


def kit_parts() -> dict:
    out = {}
    # fixed collar on the tail cone (part of base_link)
    collar = cyl_x(0.032, -0.490, -0.472, sections=24)
    out["gimbal_base"] = save("gimbal_base", collar)

    # yaw yoke: origin at the gimbal pivot
    yoke = box([0.016, 0.104, 0.104], center=tuple(P_GIMBAL))
    yoke.vertices -= P_GIMBAL
    out["gimbal_yaw"] = save("gimbal_yaw", yoke)

    # tilt carrier + coaxial motor pod: origin at the gimbal pivot
    arm = box([0.014, 0.030, 0.095], center=(-0.490, 0.0, 0.0))
    pod = cyl_x(0.021, -0.556, -0.484, sections=24)
    pod_nose = cyl_x(0.012, -0.566, -0.556, sections=16)
    tilt = trimesh.util.concatenate([arm, pod, pod_nose])
    tilt.vertices -= P_GIMBAL
    out["gimbal_tilt"] = save("gimbal_tilt", tilt)

    # one 10x4.7-style two-blade rotor, origin at the hub, axis = +x
    hub = cyl_x(0.013, -0.008, 0.008, sections=20)
    blades = []
    for side in (+1, -1):
        bld = box([0.004, 0.112, 0.026], center=(0.0, side * 0.070, 0.0))
        bld.apply_transform(trimesh.transformations.rotation_matrix(
            math.radians(-14.0) * side, [0, 1, 0], [0, side * 0.02, 0.0]))
        blades.append(bld)
    rotor = trimesh.util.concatenate([hub] + blades)
    out["rotor"] = save("rotor", rotor)

    # four landing pegs on the X-tail tips (static, base_link)
    legs = []
    for (y, z) in LEG_YZ:
        legs.append(cyl_x(0.0065, -0.565, -0.468, y=y, z=z, sections=12))
        legs.append(cyl_x(0.012, -0.572, -0.560, y=y, z=z, sections=12))
    out["tail_legs"] = save("tail_legs", trimesh.util.concatenate(legs))
    return out


def main() -> int:
    os.makedirs(OUT, exist_ok=True)
    # remove stale v1 meshes so the folder only has what model.sdf uses
    for old in ("motor.stl", "pusher_prop.stl", "vtol_mast.stl",
                "rotor_upper.stl", "rotor_lower.stl"):
        p = os.path.join(OUT, old)
        if os.path.exists(p):
            os.remove(p)

    report = {
        "frame": "Gazebo ENU, metres, origin at CG (y_stl=-465 mm, z_stl=25 mm)",
        "source": "assembly_v36 STL exports of v38 + parts/Flaperon*.stl",
        "gimbal_pivot_m": [round(float(x), 4) for x in P_GIMBAL],
        "rotor_upper_plane_x_m": X_ROTOR_UP,
        "rotor_lower_plane_x_m": X_ROTOR_LO,
        "leg_tip_x_m": X_LEG_TIP,
        "legs_yz_m": LEG_YZ,
        "parts": [],
    }
    print("== static hull (body frame, v38) ==")
    fuselage = group("fuselage", ["WAM1_Fuselage_Front_Skin_v4.stl", "WAM1_Fus2_trim_v2.stl",
                                  "_all/Fus3.stl", "_all/Fus4.stl", "_all/Fus5_trimmed.stl",
                                  "WAM1_Nose_Tip_v2.stl"], 28000)
    wing = group("wing", ["WAM1_Wing_C_alignedB_v1.stl", "WAM1_Wing1L_alignedB_v1.stl",
                          "WAM1_Wing1R_mirrorOfL_v1.stl", "_all/Wing2L.stl", "_all/Wing2R.stl",
                          "_all/Wing3L.stl", "_all/Wing3R.stl"], 24000)
    tail = group("tail", ["_all/Tail_Hub.stl",
                          "_all/Fin_UR_v36.stl", "_all/Fin_UL_v36.stl",
                          "_all/Fin_LL_v36.stl", "_all/Fin_LR_v36.stl",
                          "_all/Key_UR_v36.stl", "_all/Key_UL_v36.stl",
                          "_all/Key_LL_v36.stl", "_all/Key_LR_v36.stl"], 32000)
    for name, m in (("fuselage", fuselage), ("wing", wing), ("tail", tail)):
        report["parts"].append(dict(save(name, m), kind="static"))

    print("== moving control surfaces (hinge frame) ==")
    for code in ("UR", "UL", "LL", "LR"):
        m, info = tail_flap(code)
        m = simplify(m, 2200)
        rep = save(f"flap_{code.lower()}", m)
        rep.update(info, kind="flap", joint=f"flap_{code.lower()}")
        report["parts"].append(rep)
        print(f"  flap_{code}: hinge {info['hinge_m']} axis {info['axis']} normal {info['normal']}")
    for side, tag in (("L", "l"), ("R", "r")):
        m, info = flaperon(side)
        m = simplify(m, 2200)
        rep = save(f"aileron_{tag}", m)
        rep.update(info, kind="aileron", joint=f"aileron_{tag}")
        report["parts"].append(rep)
        print(f"  aileron_{tag}: hinge {info['hinge_m']} axis {info['axis']} slope {info['slope_dz_dy']}")

    print("== VTOL kit (new, simulation only) ==")
    for name, info in kit_parts().items():
        info.update(kind="kit")
        report["parts"].append(info)

    with open(os.path.join(OUT, "mesh_report.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    total_kb = sum(p["size_kb"] for p in report["parts"])
    print(f"total {total_kb:.0f} kB in {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
