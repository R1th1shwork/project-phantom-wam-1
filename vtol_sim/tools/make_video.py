"""Build the proof video and overlay stills from Gazebo camera frames.

    python vtol_sim/tools/make_video.py \
        --frames vtol_sim/media/frames --csv vtol_sim/media/gz_run.csv \
        --video vtol_sim/media/videos/wam1_vtol_gazebo_flight.mp4 \
        --photos vtol_sim/media/photos

Two cameras on the aircraft: the chase camera (rear quarter, in flight) and
the hover camera (side view, while the aircraft stands on its tail).  The
frames.csv "camera" column says which one each frame came from.

Needs: pillow, imageio-ffmpeg, matplotlib (only for its DejaVu fonts).
"""
from __future__ import annotations

import argparse
import csv
import os
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

PHASE_LABEL = {
    "IDLE": "ON THE PAD  (tail-sit, standing on the X-tail pegs)",
    "TAKEOFF": "COAXIAL LIFT-OFF  (rear rotor pair, body vertical)",
    "HOLD": "TAIL-SIT HOVER",
    "TRANSITION": "PITCH-OVER  tail-sit to wing-borne flight",
    "CRUISE": "CRUISE  (wing-borne: X-tail flaps + flaperons moving, rear prop pushing)",
    "TRANSITION_BACK": "PITCH-UP  from wing-borne flight back to the tail-sit",
    "HOVER_RETURN": "TAIL-SIT HOVER  return to pad",
    "DESCENT": "VERTICAL DESCENT  (tail-sit)",
    "LANDED": "LANDED ON THE X-TAIL PEGS",
    "DONE": "MISSION COMPLETE",
}

PHOTO_PHASES = [
    ("IDLE", "00_on_pad_tail_sit"),
    ("TAKEOFF", "01_coaxial_liftoff"),
    ("HOLD", "02_tail_sit_hover"),
    ("TRANSITION", "03_pitch_over"),
    ("CRUISE", "04_cruise_wing_borne"),
    ("TRANSITION_BACK", "05_pitch_up_gimbal"),
    ("HOVER_RETURN", "06_hover_return"),
    ("DESCENT", "07_vertical_descent"),
    ("LANDED", "08_landed_tail_pegs"),
]


def font(size, bold=False):
    try:
        import matplotlib
        d = os.path.join(os.path.dirname(matplotlib.__file__), "mpl-data", "fonts", "ttf")
        name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
        return ImageFont.truetype(os.path.join(d, name), size)
    except Exception:
        return ImageFont.load_default()


def load_csv(path):
    with open(path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    out = {}
    for k in rows[0].keys():
        out[k] = [r[k] for r in rows] if k == "phase" else np.array([float(r[k]) for r in rows])
    return out


def overlay(img, te, t_ctrl, cam="chase"):
    """Draw the telemetry panel on a frame (RGB PIL image)."""
    img = img.convert("RGB")
    w, h = img.size
    dr = ImageDraw.Draw(img, "RGBA")
    s = h / 450.0
    f1 = font(int(21 * s), True)
    f2 = font(int(16 * s), True)
    f3 = font(int(14 * s))
    f4 = font(int(12 * s))

    # top bar
    dr.rectangle([0, 0, w, int(40 * s)], fill=(10, 18, 28, 190))
    dr.text((int(12 * s), int(9 * s)),
            "WAM-1 VTOL-CR  |  Gazebo Sim 10.7  |  tail-sitter, rear coaxial vector unit",
            font=f2, fill=(255, 255, 255, 255))
    tlab = f"t = {t_ctrl:5.2f} s"
    tw_t = dr.textlength(tlab, font=f2)
    dr.text((w - tw_t - int(12 * s), int(9 * s)), tlab, font=f2, fill=(255, 214, 64, 255))

    # phase banner
    phase = te["phase"][min(len(te["t"]) - 1, int(np.searchsorted(te["t"], t_ctrl)))]
    lab = PHASE_LABEL.get(phase, phase)
    fsz = f1
    while dr.textlength(lab, font=fsz) > w - int(40 * s) and fsz.size > int(11 * s):
        fsz = font(fsz.size - 1, True)
    dr.rectangle([0, h - int(36 * s), w, h], fill=(10, 18, 28, 190))
    dr.rectangle([0, h - int(36 * s), int(9 * s), h], fill=(255, 179, 0, 255))
    dr.text((int(18 * s), h - int(31 * s)), lab, font=fsz, fill=(255, 255, 255, 255))

    # telemetry box, left side under the top bar
    ip = lambda k: float(np.interp(t_ctrl, te["t"], te[k]))
    z, V, tilt = ip("z"), ip("V"), ip("tilt_deg")
    gp, gy = ip("gp_deg"), ip("gy_deg")
    Trot, Ttop, Tbot = ip("T_total"), ip("T_top"), ip("T_bot")
    roll, pitch = ip("roll_deg"), ip("pitch_deg")
    du, dl, da = ip("du_deg"), ip("dl_deg"), ip("da_deg")
    lines = [
        f"alt {z:5.1f} m   speed {V:5.1f} m/s   body tilt {tilt:5.1f} deg (0 = on tail, 90 = level)",
        f"rear coaxial T {Trot:4.1f} N (top {Ttop:4.1f} / bot {Tbot:4.1f})   gimbal pitch {gp:+5.1f}  yaw {gy:+5.1f} deg",
        f"X-tail flaps  UR {du:+5.1f}  LR {dl:+5.1f} deg   flaperons {da:+5.1f} deg   roll {roll:+5.1f}  pitch {pitch:+5.1f}",
    ]
    lh = int(20 * s)
    bw = int(max(dr.textlength(x, font=f3) for x in lines) + 20 * s)
    bh = lh * len(lines) + int(12 * s)
    x0, y0 = int(10 * s), int(48 * s)
    dr.rectangle([x0, y0, x0 + bw, y0 + bh], fill=(10, 18, 28, 155))
    for i, x in enumerate(lines):
        dr.text((x0 + int(10 * s), y0 + int(6 * s) + i * lh), x, font=f3,
                fill=(235, 245, 255, 255))

    # bottom right tag
    tag = ("chase camera on aircraft (simulated sensor)" if cam == "chase"
           else "hover camera on aircraft (simulated sensor)")
    tw = dr.textlength(tag, font=f4)
    dr.text((w - tw - int(10 * s), h - int(34 * s) - int(17 * s)), tag, font=f4,
            fill=(255, 255, 255, 235))
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", required=True)
    ap.add_argument("--csv", required=True)
    ap.add_argument("--video", required=True)
    ap.add_argument("--photos", required=True)
    ap.add_argument("--fps", type=int, default=10)
    ap.add_argument("--max-frames", type=int, default=0)
    args = ap.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(args.video)), exist_ok=True)
    os.makedirs(args.photos, exist_ok=True)
    te = load_csv(args.csv)

    with open(os.path.join(args.frames, "frames.csv"), encoding="utf-8") as f:
        meta = list(csv.DictReader(f))
    if args.max_frames:
        meta = meta[:args.max_frames]
    print(f"frames: {len(meta)}")
    t_arr = te["t"]
    phases_csv = te["phase"]

    def phase_at(tc):
        return phases_csv[min(len(t_arr) - 1, int(np.searchsorted(t_arr, tc)))]

    # photo moments: a frame ~1 s into each key phase (cruise: mid-cruise)
    for ph, name in PHOTO_PHASES:
        cand = [m for m in meta if phase_at(float(m["t_ctrl"])) == ph]
        if not cand:
            print("no frames for", ph)
            continue
        if ph == "CRUISE":
            tc_mid = 0.5 * (float(cand[0]["t_ctrl"]) + float(cand[-1]["t_ctrl"]))
            pick = min(cand, key=lambda m: abs(float(m["t_ctrl"]) - tc_mid))
        else:
            t_start = float(cand[0]["t_ctrl"])
            t_end = float(cand[-1]["t_ctrl"])
            t_want = min(t_start + 1.0, 0.5 * (t_start + t_end))
            pick = min(cand, key=lambda m: abs(float(m["t_ctrl"]) - t_want))
        t_c = float(pick["t_ctrl"])
        img = Image.open(os.path.join(args.frames, pick["file"]))
        im2 = overlay(img, te, t_c, pick.get("camera", "chase"))
        out = os.path.join(args.photos, name + ".jpg")
        im2.save(out, quality=92)
        print("photo:", out, "t=", round(t_c, 2))

    # video
    import imageio_ffmpeg
    ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    w0, h0 = Image.open(os.path.join(args.frames, meta[0]["file"])).size
    cmd = [ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{w0}x{h0}", "-r", str(args.fps), "-i", "-",
           "-c:v", "libx264", "-preset", "medium", "-crf", "24",
           "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.video]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    last = None
    for n, m in enumerate(meta):
        t_c = float(m["t_ctrl"])
        img = Image.open(os.path.join(args.frames, m["file"]))
        im2 = overlay(img, te, t_c, m.get("camera", "chase"))
        if im2.size != (w0, h0):
            im2 = im2.resize((w0, h0))
        last = im2
        proc.stdin.write(im2.tobytes())
        if n % 100 == 0:
            print(f"encode {n}/{len(meta)} t={t_c:.1f}s", flush=True)
    proc.stdin.close()
    rc = proc.wait()
    print("ffmpeg rc:", rc, "->", args.video)
    if last is not None:
        last.save(os.path.join(os.path.dirname(os.path.abspath(args.video)),
                               "video_thumbnail.jpg"), quality=90)
    return 0 if rc == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
