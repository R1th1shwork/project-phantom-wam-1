"""Build the proof video and overlay stills from Gazebo chase-camera frames.

    python vtol_sim/tools/make_video.py \
        --frames vtol_sim/media/frames --csv vtol_sim/media/gz_run.csv \
        --video vtol_sim/media/videos/wam1_vtol_gazebo_flight.mp4 \
        --photos vtol_sim/media/photos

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
    "IDLE": "IDLE on pad", "TAKEOFF": "COAXIAL TAKEOFF (vectored hover climb)",
    "HOLD": "HOVER HOLD", "TRANSITION": "TRANSITION to wing-borne flight",
    "CRUISE": "CRUISE (wing-borne, X-tail + pusher)",
    "TRANSITION_BACK": "TRANSITION BACK (thrust vector braking)",
    "HOVER_RETURN": "HOVER RETURN to pad", "DESCENT": "VERTICAL DESCENT",
    "LANDED": "LANDED", "DONE": "MISSION COMPLETE",
}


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


def overlay(img, te, t_ctrl, t_sim, w, h, big=False):
    """Draw the telemetry panel on a frame (RGB PIL image)."""
    img = img.convert("RGB")
    dr = ImageDraw.Draw(img, "RGBA")
    s = h / 540.0
    f1 = font(int(22 * s), True)
    f2 = font(int(17 * s), True)
    f3 = font(int(15 * s))
    f4 = font(int(13 * s))

    # top bar
    dr.rectangle([0, 0, w, int(44 * s)], fill=(10, 18, 28, 185))
    dr.text((int(14 * s), int(10 * s)), "WAM-1 VTOL-CR  |  Gazebo Sim 10.7 (Jetty)  |  v38 + coaxial kit",
            font=f2, fill=(255, 255, 255, 255))
    tlab = f"t = {t_ctrl:5.2f} s"
    tw_t = dr.textlength(tlab, font=f2)
    dr.text((w - tw_t - int(14 * s), int(11 * s)), tlab, font=f2, fill=(255, 214, 64, 255))

    # phase banner
    phase = te["phase"][min(len(te["t"]) - 1, int(np.searchsorted(te["t"], t_ctrl)))]
    lab = PHASE_LABEL.get(phase, phase)
    tw = dr.textlength(lab, font=f1)
    dr.rectangle([0, h - int(38 * s), w, h], fill=(10, 18, 28, 185))
    dr.rectangle([0, h - int(38 * s), int(10 * s), h], fill=(255, 179, 0, 255))
    dr.text((int(20 * s), h - int(33 * s)), lab, font=f1, fill=(255, 255, 255, 255))
    if tw > w:
        pass

    # telemetry box, left side under the top bar
    z = float(np.interp(t_ctrl, te["t"], te["z"]))
    V = float(np.interp(t_ctrl, te["t"], te["V"]))
    tilt = float(np.interp(t_ctrl, te["t"], te["tilt_deg"]))
    vec = float(np.interp(t_ctrl, te["t"], te["vector_deg"]))
    Trot = float(np.interp(t_ctrl, te["t"], te["T_total"]))
    Tp = float(np.interp(t_ctrl, te["t"], te["T_pusher"]))
    roll = float(np.interp(t_ctrl, te["t"], te["roll_deg"]))
    pitch = float(np.interp(t_ctrl, te["t"], te["pitch_deg"]))
    lines = [
        f"alt {z:5.1f} m    speed {V:5.1f} m/s",
        f"rotor tilt {tilt:5.1f} deg  side {vec:+5.1f} deg  thrust {Trot:4.1f} N",
        f"pusher {Tp:4.1f} N   roll {roll:+5.1f} deg   pitch {pitch:+5.1f} deg",
    ]
    lh = int(22 * s)
    bw = int(max(dr.textlength(x, font=f3) for x in lines) + 22 * s)
    bh = lh * len(lines) + int(14 * s)
    x0, y0 = int(12 * s), int(54 * s)
    dr.rectangle([x0, y0, x0 + bw, y0 + bh], fill=(10, 18, 28, 150))
    for i, x in enumerate(lines):
        dr.text((x0 + int(11 * s), y0 + int(7 * s) + i * lh), x, font=f3,
                fill=(235, 245, 255, 255))

    # bottom right tag
    tag = "chase camera on aircraft (simulated sensor)"
    tw = dr.textlength(tag, font=f4)
    dr.text((w - tw - int(12 * s), h - int(38 * s) - int(20 * s)), tag, font=f4,
            fill=(255, 255, 255, 230))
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

    # choose photo moments: first frame of key phases (+ near the end of descent)
    wanted = {}
    order = ["TAKEOFF", "TRANSITION", "CRUISE", "TRANSITION_BACK", "HOVER_RETURN",
             "DESCENT"]
    names = {"TAKEOFF": "01_takeoff_hover", "TRANSITION": "02_transition",
             "CRUISE": "03_cruise", "TRANSITION_BACK": "04_transition_back",
             "HOVER_RETURN": "05_hover_return", "DESCENT": "06_descent"}
    seen = set()
    for i, m in enumerate(meta):
        t_c = float(m["t_ctrl"])
        ph = te["phase"][int(np.searchsorted(te["t"], t_c))]
        if ph in wanted or ph not in order:
            continue
        # pick a frame a little into the phase so the view has settled
        rows_in = [j for j, mm in enumerate(meta)
                   if abs(float(mm["t_ctrl"]) - t_c) < 4.0]
        pick = rows_in[len(rows_in) // 2] if rows_in else i
        wanted[ph] = (pick, t_c)
    # cruise photo: mid-cruise instead of start
    for ph in order:
        if ph in wanted:
            pick, _ = wanted[ph]
            if ph == "CRUISE":
                tcr = te["t"][np.array(te["phase"]) == "CRUISE"]
                if len(tcr):
                    tmid = float(np.median(tcr))
                    cand = [j for j, mm in enumerate(meta)
                            if abs(float(mm["t_ctrl"]) - tmid) < 1.0]
                    if cand:
                        pick = cand[len(cand) // 2]
            seen.add(ph)
            m = meta[pick]
            t_c = float(m["t_ctrl"])
            t_s = float(m["t_sim"])
            img = Image.open(os.path.join(args.frames, m["file"]))
            im2 = overlay(img, te, t_c, t_s, img.width, img.height)
            out = os.path.join(args.photos, names[ph] + ".jpg")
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
        t_s = float(m["t_sim"])
        img = Image.open(os.path.join(args.frames, m["file"]))
        im2 = overlay(img, te, t_c, t_s, img.width, img.height)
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
