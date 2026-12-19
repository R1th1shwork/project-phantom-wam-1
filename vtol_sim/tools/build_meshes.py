"""Build the Gazebo meshes for the WAM-1 VTOL simulation from the v38 STL files.

Source: the v38 assembly parts exported in ``assembly_v36/`` (v38 = the
13 Dec 2026 assembly: new front fuselage skin, aligned wing, v36 X-tail).

Frames
------
Source STL (mm): x = span, y = length (nose at y = -189, tail at y = -950),
z = up.  Forward is +y.
Gazebo (m): x = forward, y = left, z = up.  Origin = CG at y = -465 mm,
z = 25 mm (the CG position from the 13 Dec simulation report, build C).

Run from the repo root:
    python vtol_sim/tools/build_meshes.py
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
SRC = os.path.join(REPO, "assembly_v36")
OUT = os.path.join(REPO, "vtol_sim", "gazebo", "models", "wam1_vtol", "meshes")

# CG used for the simulation (from WAM1_Simulation_Report.md, build C)
Y_CG_MM = -465.0
Z_CG_MM = 25.0


def to_gazebo(mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    v = np.asarray(mesh.vertices, dtype=np.float64).copy()
    x = (v[:, 1] + 465.0) / 1000.0
    y = -v[:, 0] / 1000.0
    z = (v[:, 2] - 25.0) / 1000.0
    out = mesh.copy()
    out.vertices = np.column_stack([x, y, z])
    return out


def load(rel: str) -> trimesh.Trimesh:
    path = os.path.join(SRC, rel)
    m = trimesh.load(path, force="mesh")
    return to_gazebo(m)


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


def group(name: str, files: list[str], target_faces: int) -> dict:
    parts = []
    for f in files:
        p = os.path.join(SRC, f)
        if not os.path.exists(p):
            raise FileNotFoundError(p)
        parts.append(load(f))
    mesh = trimesh.util.concatenate(parts)
    raw = len(mesh.faces)
    mesh = simplify(mesh, target_faces)
    mesh.export(os.path.join(OUT, name + ".stl"))
    lo, hi = mesh.bounds
    info = {
        "file": name + ".stl",
        "sources": files,
        "faces_raw": int(raw),
        "faces_out": int(len(mesh.faces)),
        "size_kb": round(os.path.getsize(os.path.join(OUT, name + ".stl")) / 1024.0, 1),
        "min_m": [round(float(x), 3) for x in lo],
        "max_m": [round(float(x), 3) for x in hi],
    }
    print(f"{name:14s} faces {raw:7d} -> {len(mesh.faces):6d}  "
          f"x[{lo[0]:+.3f},{hi[0]:+.3f}] y[{lo[1]:+.3f},{hi[1]:+.3f}] z[{lo[2]:+.3f},{hi[2]:+.3f}]  "
          f"{info['size_kb']} kB")
    return info


def box(extents, center=(0, 0, 0), rot_z=0.0) -> trimesh.Trimesh:
    m = trimesh.creation.box(extents=extents)
    if rot_z:
        m.apply_transform(trimesh.transformations.rotation_matrix(rot_z, [0, 0, 1]))
    m.apply_translation(center)
    return m


def vtol_kit() -> list[dict]:
    """New VTOL parts (not in v38): low-profile mount, gimbal and coaxial rotors.

    One coaxial counter-rotating pair of 10x4.7 props just above the wing
    centre (rotor planes at z = 0.122 and 0.146 m, thrust line 0.10 m above
    the CG), on a 2-axis thrust-vector gimbal.  Simulation concept only.
    """
    out = []
    # mast + gimbal housing, from the wing top (z ~ 0.04) up to z = 0.20
    mast = box([0.085, 0.026, 0.052], center=(0.005, 0.0, 0.064))
    foot = box([0.15, 0.08, 0.014], center=(0.005, 0.0, 0.044))
    housing = trimesh.creation.cylinder(radius=0.036, height=0.044, sections=24)
    housing.apply_translation([0.005, 0.0, 0.088])
    gimbal = box([0.095, 0.095, 0.012], center=(0.005, 0.0, 0.066))
    kit = trimesh.util.concatenate([mast, foot, housing, gimbal])
    kit.export(os.path.join(OUT, "vtol_mast.stl"))
    out.append({"file": "vtol_mast.stl", "faces_out": int(len(kit.faces)),
                "size_kb": round(os.path.getsize(os.path.join(OUT, "vtol_mast.stl")) / 1024.0, 1),
                "what": "VTOL mast, wing foot and tilt gimbal (new part, simulation only)"})

    # two 10 inch (254 mm) two-blade props, upper and lower, offset by 90 deg
    for label, z, angle in (("rotor_upper", 0.122, 0.0), ("rotor_lower", 0.146, np.pi / 2)):
        hub = trimesh.creation.cylinder(radius=0.014, height=0.018, sections=20)
        hub.apply_translation([0.0, 0.0, 0.0])
        blades = []
        for side in (+1, -1):
            b = box([0.024, 0.110, 0.004], center=(0.0, side * 0.068, 0.0), rot_z=0.0)
            # slight blade pitch look: rotate about the blade span (y) axis
            b.apply_transform(trimesh.transformations.rotation_matrix(np.radians(12) * side, [0, 1, 0], [0, side * 0.068, 0]))
            blades.append(b)
        prop = trimesh.util.concatenate([hub] + blades)
        prop.apply_transform(trimesh.transformations.rotation_matrix(angle, [0, 0, 1]))
        prop.apply_translation([0.005, 0.0, z])
        prop.export(os.path.join(OUT, label + ".stl"))
        out.append({"file": label + ".stl", "faces_out": int(len(prop.faces)),
                    "size_kb": round(os.path.getsize(os.path.join(OUT, label + ".stl")) / 1024.0, 1),
                    "what": f"coaxial 10x4.7 rotor, {'upper' if 'upper' in label else 'lower'} (new part, simulation only)"})
    return out


def main() -> int:
    os.makedirs(OUT, exist_ok=True)
    report = {"frame": "Gazebo ENU, metres, origin at CG (y_stl=-465 mm, z_stl=25 mm)",
              "source": "assembly_v36 STL exports of v38", "groups": []}
    groups = [
        ("fuselage", ["WAM1_Fuselage_Front_Skin_v4.stl", "WAM1_Fus2_trim_v2.stl",
                      "_all/Fus3.stl", "_all/Fus4.stl", "_all/Fus5_trimmed.stl",
                      "WAM1_Nose_Tip_v2.stl"], 28000),
        ("wing", ["WAM1_Wing_C_alignedB_v1.stl", "WAM1_Wing1L_alignedB_v1.stl",
                  "WAM1_Wing1R_mirrorOfL_v1.stl", "_all/Wing2L.stl", "_all/Wing2R.stl",
                  "_all/Wing3L.stl", "_all/Wing3R.stl"], 24000),
        ("tail", ["_all/Tail_Hub.stl",
                  "_all/Fin_UR_v36.stl", "_all/Fin_UL_v36.stl", "_all/Fin_LL_v36.stl", "_all/Fin_LR_v36.stl",
                  "_all/Flap_UR_v36.stl", "_all/Flap_UL_v36.stl", "_all/Flap_LL_v36.stl", "_all/Flap_LR_v36.stl",
                  "_all/Key_UR_v36.stl", "_all/Key_UL_v36.stl", "_all/Key_LL_v36.stl", "_all/Key_LR_v36.stl"], 36000),
        ("motor", ["_all/Motor_Pod.stl", "_all/Ref_A2212_motor.stl", "_all/Ref_XMount_cross.stl"], 9000),
        ("pusher_prop", ["_all/Ref_Prop_10in_disc.stl"], 500),
    ]
    print("== v38 airframe meshes (mm -> m, CG origin) ==")
    for name, files, target in groups:
        report["groups"].append(group(name, files, target))
    print("== VTOL kit meshes (new, simulation only) ==")
    report["groups"].extend(vtol_kit())
    with open(os.path.join(OUT, "mesh_report.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    total_kb = sum(g["size_kb"] for g in report["groups"])
    print(f"total {total_kb:.0f} kB in {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
