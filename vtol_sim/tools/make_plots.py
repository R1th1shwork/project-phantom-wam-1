"""Telemetry plots from a WAM-1 VTOL-CR (v2 tail-sitter) run CSV.

    python vtol_sim/tools/make_plots.py --csv vtol_sim/media/gz_run.csv \
        --out-dir vtol_sim/media/photos --tag gazebo
"""
from __future__ import annotations

import argparse
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

PHASE_COLORS = {
    "IDLE": "#9e9e9e", "TAKEOFF": "#43a047", "HOLD": "#66bb6a",
    "TRANSITION": "#1e88e5", "CRUISE": "#1565c0",
    "TRANSITION_BACK": "#8e24aa", "HOVER_RETURN": "#fb8c00",
    "DESCENT": "#f4511e", "LANDED": "#6d4c41", "DONE": "#212121",
}

# planned course: pad -> waypoints -> pad (same list as wam1_vtol.WAYPOINTS)
WPS = [(0, 0), (75, 0), (120, 0), (160, 40), (125, 85), (45, 85), (30, 60), (0, 8), (0, 0)]


def load(csv_path):
    with open(csv_path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    cols = {}
    for k in rows[0].keys():
        if k in ("phase",):
            cols[k] = [r[k] for r in rows]
        else:
            cols[k] = np.array([float(r[k]) for r in rows])
    return cols


def phase_spans(t, phases):
    spans = []
    i0 = 0
    for i in range(1, len(phases) + 1):
        if i == len(phases) or phases[i] != phases[i0]:
            spans.append((phases[i0], t[i0], t[i - 1]))
            i0 = i
    return spans


def shade(ax, spans):
    for name, a, b in spans:
        ax.axvspan(a, b, color=PHASE_COLORS.get(name, "#cccccc"), alpha=0.12, lw=0)


def flight_profile(c, out_png, tag):
    t = c["t"]
    spans = phase_spans(t, c["phase"])
    fig, axs = plt.subplots(3, 2, figsize=(13, 9.0), sharex=True)
    fig.suptitle(f"WAM-1 VTOL-CR tail-sitter flight profile ({tag} run) - Gazebo Sim 10.7, 6-DOF",
                 fontsize=14, fontweight="bold")

    ax = axs[0, 0]
    shade(ax, spans)
    ax.plot(t, c["z"], color="#1565c0", lw=1.8, label="altitude z (m)")
    ax.plot(t, c["V"], color="#e65100", lw=1.4, label="airspeed V (m/s)")
    ax.set_ylabel("m  /  m/s")
    ax.set_title("Altitude and airspeed")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    ax = axs[0, 1]
    shade(ax, spans)
    ax.plot(t, c["tilt_deg"], color="#2e7d32", lw=1.8,
            label="body tilt (deg, 0 = on tail, 90 = level)")
    ax.set_ylabel("deg")
    ax.set_ylim(-5, 100)
    ax.grid(alpha=0.3)
    ax2 = ax.twinx()
    ax2.plot(t, c["gp_deg"], color="#ad1457", lw=1.1, label="gimbal pitch (deg)")
    ax2.plot(t, c["gy_deg"], color="#6a1b9a", lw=1.1, label="gimbal yaw (deg)")
    ax2.set_ylabel("gimbal deg")
    ax2.set_ylim(-27, 27)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="center right", fontsize=7.5)
    ax.set_title("Pitch-over and rear gimbal vectoring")

    ax = axs[1, 0]
    shade(ax, spans)
    ax.plot(t, c["T_total"], color="#c62828", lw=1.6, label="rear coaxial thrust (N, delivered)")
    if "T_top" in c:
        ax.plot(t, c["T_top"], color="#ef6c00", lw=0.9, alpha=0.8, label="upper rotor (N)")
        ax.plot(t, c["T_bot"], color="#5d4037", lw=0.9, alpha=0.8, label="lower rotor (N)")
    ax.axhline(1.55 * 9.81, color="k", ls="--", lw=0.8, label="weight 15.2 N")
    ax.set_ylabel("N")
    ax.set_title("Propulsion forces (rear coaxial pair)")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    ax = axs[1, 1]
    shade(ax, spans)
    ax.plot(t, c["roll_deg"], color="#6a1b9a", lw=1.4, label="roll (deg)")
    ax.plot(t, c["pitch_deg"], color="#00838f", lw=1.4, label="pitch (deg)")
    ax.set_ylabel("deg")
    ax.set_title("Attitude")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    ax = axs[2, 0]
    shade(ax, spans)
    ax.plot(t, c["du_deg"], lw=1.3, label="X-tail flap UR hinge (deg)")
    ax.plot(t, c["dl_deg"], lw=1.3, label="X-tail flap LR hinge (deg)")
    ax.plot(t, c["da_deg"], lw=1.3, label="flaperon command da (deg, + = left TE down)")
    # hinge sum at the de, dr command limits (2 x 0.45 rad = 51.57 deg)
    lim = 2.0 * 0.45 * 180.0 / np.pi
    ax.axhline(lim, color="0.45", ls=":", lw=0.9)
    ax.axhline(-lim, color="0.45", ls=":", lw=0.9,
               label=f"LR hinge at de = dr = +-25.8 deg (+-{lim:.1f} deg)")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("deg")
    ax.set_title("Moving control surfaces (hinge angles)")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    ax = axs[2, 1]
    shade(ax, spans)
    ax.plot(t, c["vz"], color="#4e342e", lw=1.3, label="vertical speed vz (m/s)")
    alpha = c["alpha_deg"].copy()
    mask = (c["V"] < 6.0) | (np.abs(alpha) > 60.0) | (c["tilt_deg"] < 35.0)   # meaningless in the tail-sit
    alpha[mask] = np.nan
    ax.plot(t, alpha, color="#558b2f", lw=1.2, label="angle of attack (deg)")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("m/s  /  deg")
    ax.set_title("Vertical speed and angle of attack")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    for ax in axs[0]:
        ax.tick_params(labelbottom=False)
    for ax in axs[1]:
        ax.tick_params(labelbottom=False)
    uniq = {}
    for n, _, _ in spans:
        uniq.setdefault(n, plt.Line2D([0], [0], color=PHASE_COLORS.get(n, "#ccc"),
                                      lw=6, label=n))
    fig.legend(list(uniq.values()), list(uniq.keys()), loc="lower center",
               ncol=min(len(uniq), 6), fontsize=8, frameon=False)
    fig.tight_layout(rect=(0, 0.04, 1, 0.96))
    fig.savefig(out_png, dpi=130)
    plt.close(fig)
    print("saved", out_png)


def trajectory(c, out_png, tag):
    t = c["t"]
    spans = phase_spans(t, c["phase"])
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(13, 5.8),
                                  gridspec_kw={"width_ratios": [1.35, 1]})
    fig.suptitle(f"WAM-1 VTOL-CR tail-sitter mission ({tag} run) - coast waypoint course and return",
                 fontsize=13, fontweight="bold")
    # land / sea (same bands as the Gazebo world)
    ax.set_facecolor("#e8d8b8")
    ax.axhspan(38, 150, color="#9fd0e8", alpha=0.85, zorder=0)
    ax.axhline(38, color="#1565c0", lw=1.0)
    ax.text(-25, 43, "sea (y > 38 m)", color="#0d47a1", fontsize=9, style="italic")
    ax.text(-25, 30, "land / beach", color="#6d4c41", fontsize=9, style="italic")
    ax.add_patch(plt.Circle((0, 0), 0.85, color="#333333", zorder=2))
    ax.add_patch(plt.Circle((0, 0), 0.55, color="#f9a825", zorder=3))
    wx, wy = zip(*WPS)
    ax.plot(wx, wy, "--", color="#757575", lw=1.0, zorder=1, label="planned course")
    ax.plot(wx[1:-1], wy[1:-1], "+", color="#616161", ms=8, mew=1.4, zorder=4)
    for i, (px_, py_) in enumerate(WPS[1:-1], 1):
        ax.annotate(f"WP{i}", (px_, py_), textcoords="offset points", xytext=(5, 5),
                    fontsize=8, color="#424242")
    for name, a, b in spans:
        m = (t >= a) & (t <= b)
        if m.sum() < 2:
            continue
        ax.plot(c["x"][m], c["y"][m], color=PHASE_COLORS.get(name, "#888888"),
                lw=2.2 if name == "CRUISE" else 1.7, zorder=5, label=name)
    ax.set_xlim(-40, 190)
    ax.set_ylim(-30, 115)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    ax.grid(alpha=0.25)
    uniq = {}
    for name, a, b in spans:
        uniq.setdefault(name, plt.Line2D([0], [0], color=PHASE_COLORS.get(name, "#888"),
                                         lw=3, label=name))
    ax.legend(list(uniq.values()), list(uniq.keys()), loc="lower right", fontsize=7.5,
              framealpha=0.92, ncol=2)
    ax.annotate("pad (0, 0)\nvertical take-off and landing", (0, 0), textcoords="offset points",
                xytext=(8, -22), fontsize=8)

    # side view
    shade(ax2, spans)
    ax2.plot(t, c["z"], color="#1565c0", lw=1.8)
    ax2.set_xlabel("time (s)")
    ax2.set_ylabel("altitude z (m)")
    ax2.set_title("Altitude profile")
    ax2.grid(alpha=0.3)
    ax2.set_ylim(0, 34)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out_png, dpi=130)
    plt.close(fig)
    print("saved", out_png)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--tag", default="gazebo")
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    c = load(args.csv)
    flight_profile(c, os.path.join(args.out_dir, f"flight_profile_{args.tag}.png"), args.tag)
    trajectory(c, os.path.join(args.out_dir, f"mission_map_{args.tag}.png"), args.tag)


if __name__ == "__main__":
    main()
