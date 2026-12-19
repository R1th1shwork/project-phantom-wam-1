# WAM-1 VTOL-CR — proof of run and media index

Everything below was run on this machine on 19 Dec 2026. Commands are shown
with the outputs that were actually printed. The meshes were built from our WAM-1
CAD, which is kept in our private CAD repo.

## 1. Tools and environment

| Tool | Version / note |
|---|---|
| Gazebo Sim | **10.7.0 (Jetty)**, conda-forge via pixi, headless (`gz sim -v 3 -s -r`) |
| gz-transport / gz-msgs Python | 15.2.1 / 12.1.0, inside the same pixi env (`gazebo/pixi.toml`) |
| Python (tools, plots, video, AI) | Python 3.14, numpy, pillow, matplotlib, imageio-ffmpeg, onnxruntime |
| World | `gazebo/worlds/wam1_coast.sdf`, world name `wam1_coast`, 250 Hz physics |
| Model | `gazebo/models/wam1_vtol/model.sdf`, 11 links, 10 revolute joints, meshes rebuilt from our private CAD repo's v38 STLs |
| Cameras | `chase_camera` (rear quarter) and `hover_camera` (side), 800x450, 10 Hz, OGRE2 headless |

## 2. Meshes and model

```
python vtol_sim/tools/build_meshes.py
```

Produces 14 STL files in `gazebo/models/wam1_vtol/meshes/` (4.8 MB total) and
`mesh_report.json`: faces out 28 000 (fuselage), 24 000 (wing), 32 000 (tail),
2 200 each (flap_ur/ul/ll/lr, aileron_l/r), kit parts 96 / 12 / 172 / 104 / 384
(gimbal_base, gimbal_yaw, gimbal_tilt, rotor, tail_legs). `mesh_report.json`
lists the hinge point and hinge axis of each moving surface in the model
frame. Bounding boxes confirm the frame conversion: nose at x = +0.276 m,
tail at x = -0.486 m, wing from y = -0.498 to +0.498 m.

## 3. Unit tests

```
python -m unittest discover -s vtol_sim/tests -v
```

```
Ran 14 tests in 0.190s

OK
```

Covers quaternion/euler round trip, wing lift and drag vs angle of attack,
flap mix (UR/UL/LL/LR) and hinge saturation, flaperon roll moment, gimbal
thrust-vector axis and gimbal limits, hover thrust near weight, coaxial
differential yaw torque, rear-pair thrust vs airspeed, take-off and landing
phase sequence, controller step on the tail-sit state.

## 4. Joint probe in Gazebo

`probe_joints.py` (temp folder, not in the repo) published a step target to
each `/model/wam1_vtol/joint/<joint>/cmd_pos` topic and read the link poses
back from `dynamic_pose/info`:

| Joint | Command (rad) | Measured (rad) |
|---|---|---|
| `j_flap_ur`, `j_flap_ul`, `j_flap_ll`, `j_flap_lr` | +0.30 | +0.305 |
| `j_aileron_l` / `j_aileron_r` | ±0.25 | +0.254 / −0.254 |
| `j_gimbal_yaw` | +0.20 | +0.203 |
| `j_gimbal_tilt` | +0.15 | +0.152 |
| `j_rotor_up`, `j_rotor_bot` | velocity command | ±2.12 rad |

The model stayed standing at z = 0.565 m on its pegs; the link poses of the
joints that were not commanded reported no motion ("moved 0.0").

## 5. Stand-alone 6-DOF check (no Gazebo)

```
python vtol_sim/tools/sim_local.py --out vtol_sim/media/local_run.csv
```

```
local 6-DOF run: 1363 rows, t_done=68.14999999999796, wall 16.8s
max speed 17.50 m/s, min z 0.565 m, final phase DONE
phase timeline: IDLE@0.0s -> TAKEOFF@1.0s -> HOLD@11.4s -> TRANSITION@12.9s -> CRUISE@21.9s -> TRANSITION_BACK@43.0s -> HOVER_RETURN@50.5s -> DESCENT@51.6s -> LANDED@66.2s
cruise: mean V 16.76 m/s, alt 20.1..26.6 m, max |roll| 31.7 deg, mean |pitch| 6.2 deg, mean T 1.59 N, max |de| 3.5 deg, max |da| 10.2 deg
final: x -0.03 y -0.05 z 0.565 m, xy distance to pad 0.06 m
csv: vtol_sim/media/local_run.csv
RESULT: PASS
```

A 9-variant sweep of the TRANSITION_BACK parameters in the local runner (temp
script `sweep.py`, not in the repo) reaches LANDED / DONE for all 9 variants.

## 6. Gazebo run

```
cd vtol_sim/gazebo
pixi run python ../tools/gz_run.py --out ../media/gz_run.csv --frames ../media/frames
```

Raw console output of the run used for the video and plots
(`media/gz_run_stdout.log`):

```
started gz sim pid 24100; log ...\vtol_sim\media\gz_server.log
subscribe pose=True chase=True hover=True
connected: sim time 0.45 s, spawn z 0.565 m, camera frames chase 4 hover 4
  t= 10.0s TAKEOFF         x=  -0.1 y=  -0.0 z= 17.8 V= 2.0 (wall    10s)
  t= 20.0s TRANSITION      x=  40.6 y=  -0.0 z= 21.2 V=13.4 (wall    20s)
  t= 30.0s CRUISE          x= 170.3 y=  59.5 z= 20.3 V=16.4 (wall    32s)
  t= 40.0s CRUISE          x=  49.7 y=  94.0 z= 20.6 V=17.0 (wall    46s)
  t= 50.0s TRANSITION_BACK x=  -2.5 y=   2.3 z= 28.9 V= 3.6 (wall    65s)
  t= 60.0s DESCENT         x=  -0.1 y=  -0.1 z= 10.8 V= 2.0 (wall    94s)
  t= 70.0s DONE            x=  -0.0 y=  -0.0 z=  0.6 V= 0.0 (wall   137s)
gazebo run: 1404 rows, 705 frames, t_done=68.168, final phase DONE, wall 137.8s, status done
max speed 17.49 m/s, min z 0.564 m
phase timeline: IDLE@0.0s -> TAKEOFF@1.0s -> HOLD@11.4s -> TRANSITION@12.9s -> CRUISE@21.9s -> TRANSITION_BACK@43.1s -> HOVER_RETURN@50.5s -> DESCENT@51.6s -> LANDED@66.2s -> DONE@68.2s
cruise: mean V 16.76 m/s, alt 20.1..26.6 m, max |roll| 31.5 deg, mean |pitch| 6.1 deg, mean T 1.56 N, max |de| 3.5 deg, max |da| 10.7 deg
final: x -0.02 y -0.05 z 0.565 m, xy distance to pad 0.05 m
csv: ...\vtol_sim\media\gz_run.csv
RESULT: PASS
EXIT=0
```

Notes on the Gazebo log:
- The world ran headless; the only render message is the harmless
  `Ogre2Camera::SetVisibilityMask: Mask bits c0000000 are set but will be ignored`.
- Wall time was 137.8 s for 68.2 s of flight (rendering 705 camera frames from
  two cameras in software is the slow part).
- This run uses the corrected link poses (gimbal tilt and both rotors at the
  tail) and the raised flap joint limit (±0.92 rad).

### Gazebo telemetry summary (from `media/gz_run.csv`, 1404 rows at 20 Hz)

```
IDLE             0.00 ..  0.96 s   z 0.56..0.56
TAKEOFF          1.00 .. 11.30 s   z 0.57..19.66   vz 0.01..2.00   T 13.25..22.60 N
HOLD            11.36 .. 12.81 s   z 19.70..20.03  T 13.82..15.02 N (top 6.91..7.51 / bot 6.91..7.51)
TRANSITION      12.86 .. 21.82 s   V 0.02..16.23   z 19.62..25.80  T 5.23..15.39 N  tilt 0.01..78.25 deg
CRUISE          21.86 .. 43.00 s   V 15.83..17.28  z 20.08..26.59  roll -31.52..0.00  pitch -3.00..11.71
                                   T 0.78..1.99 N  de -0.91..3.46   da -10.74..7.87 deg
TRANSITION_BACK 43.05 .. 50.46 s   V 3.03..17.49   z 21.09..30.39  T 0.34..14.97 N  tilt 3.05..86.76 deg
                                   de -25.78..25.78  dr -25.78..25.78  dl -51.57..51.57  du -14.38..0.00  da -6.10..5.20
HOVER_RETURN    50.50 .. 51.50 s   V 1.42..2.98    z 27.44..28.52  T 13.08..14.99 N
DESCENT         51.55 .. 66.15 s   vz -1.99..-0.17  z 0.60..27.38   T 12.11..16.76 N
LANDED          66.20 .. 68.15 s   x -0.03..-0.02  y -0.05..-0.05  z 0.56..0.59
DONE            68.20 .. 70.15 s   motors off
max |gimbal pitch| 13.4 deg, max |gimbal yaw| 7.1 deg
final: x -0.02 y -0.05 z 0.565 m  ->  0.05 m from pad centre
```

### Check of the ±51.6° flap spike at t ≈ 46 s

CSV rows from `media/gz_run.csv` (columns `t`, `de_deg`, `dr_deg`, `da_deg`,
`du_deg`, `dl_deg`):

```
46.16  de  25.78  dr  25.78  da -5.09  du 0.0  dl -51.57
46.204 de -25.78  dr -25.78  da -4.69  du 0.0  dl  51.57
46.256 de -25.78  dr -25.78  da -4.22  du 0.0  dl  51.57
46.304 de   0.00  dr   0.00  da  0.00  du 0.0  dl  -0.00
46.352 de  25.78  dr  25.78  da -3.30  du 0.0  dl -51.57
46.404 de  25.78  dr  25.78  da -2.82  du 0.0  dl -51.57
46.46  de -25.78  dr -25.78  da -2.30  du 0.0  dl  51.57
46.5   de  25.78  dr  25.78  da -1.94  du 0.0  dl -51.57
46.552 de  25.78  dr  25.78  da -1.55  du 0.0  dl -51.57
46.604 de   0.00  dr   0.00  da  0.00  du 0.0  dl  -0.00
```

`dl = −de − dr`: at the ±0.45 rad (25.78°) command limit of `de` and `dr`,
the LR hinge is at ∓51.57° = ∓0.90 rad, inside the ±0.92 rad joint limit.
`da` (flaperons) max |10.74°| in the whole run. The sign flip between rows is
controller chattering at the command limit; it is listed as a rough edge in
the report.

## 7. Plots, photos and video

```
python vtol_sim/tools/make_plots.py --csv vtol_sim/media/gz_run.csv --out-dir vtol_sim/media/photos --tag gazebo
python vtol_sim/tools/make_plots.py --csv vtol_sim/media/local_run.csv --out-dir vtol_sim/media/photos --tag local
python vtol_sim/tools/make_video.py --frames vtol_sim/media/frames --csv vtol_sim/media/gz_run.csv \
    --video vtol_sim/media/videos/wam1_vtol_gazebo_flight.mp4 --photos vtol_sim/media/photos --fps 10
```

Video file (checked with `imageio_ffmpeg.read_frames`): H.264, yuv420p,
800x450, 10 fps, 70.5 s, 0.94 MB, 705 frames. Frames come from two cameras:
378 chase, 327 hover (`frames.csv`).

| Media file | Size | What it is |
|---|---|---|
| `media/videos/wam1_vtol_gazebo_flight.mp4` | 0.94 MB | full flight, two cameras + telemetry overlay |
| `media/videos/video_thumbnail.jpg` | 52 KB | last video frame (landed) |
| `media/photos/00_on_pad_tail_sit.jpg` | 59 KB | t = 0.46 s, on the pad, standing on the X-tail pegs |
| `media/photos/01_coaxial_liftoff.jpg` | 52 KB | t = 2.04 s, coaxial lift-off |
| `media/photos/02_tail_sit_hover.jpg` | 47 KB | t = 12.06 s, tail-sit hover |
| `media/photos/03_pitch_over.jpg` | 52 KB | t = 13.86 s, pitch-over, rear gimbal + rotors |
| `media/photos/04_cruise_wing_borne.jpg` | 55 KB | t = 32.45 s, wing-borne cruise, flaps + flaperons moving, rear prop |
| `media/photos/05_pitch_up_gimbal.jpg` | 57 KB | t = 44.04 s, pitch-up, gimbal vectoring |
| `media/photos/06_hover_return.jpg` | 53 KB | t = 50.94 s, tail-sit hover return |
| `media/photos/07_vertical_descent.jpg` | 55 KB | t = 52.55 s, vertical descent |
| `media/photos/08_landed_tail_pegs.jpg` | 55 KB | t = 67.14 s, landed on the tail pegs |
| `media/photos/flight_profile_gazebo.png` | 260 KB | 6-panel telemetry plot |
| `media/photos/mission_map_gazebo.png` | 115 KB | top-down track + altitude profile |
| `media/photos/flight_profile_local.png`, `mission_map_local.png` | — | same plots for the stand-alone check |
| `media/gz_run.csv` | 677 KB | Gazebo telemetry, 1404 rows at 20 Hz |
| `media/local_run.csv` | 547 KB | stand-alone check telemetry, 1363 rows at 20 Hz |
| `media/frames/` | 12 MB, 705 JPEGs | raw camera frames (local only, not in the repo) |
| `media/gz_server.log` | 8 KB | Gazebo server log of the proof run |

The photos and plots were viewed after generation: the aircraft stands on its
tail pegs, the blue gimbal and the orange/grey rotor pair are at the tail
cone, the flaps and flaperons are visible on the X-tail and wing, and the
overlay text is readable.

## 8. AI image detector (`vtol_sim/ai/`)

```
cd vtol_sim/ai
python detect.py --image samples/coast_boat.jpg --out runs_boat
```

```
detections: 3 -> {'boat': 1, 'person': 2}
  boat          83.3%  box=[571.1, 285.6, 985.4, 536.9]
  person        67.3%  box=[849.2, 386.6, 875.9, 449.1]
  person        60.0%  box=[886.1, 376.5, 914.3, 444.0]
alerts: 3
annotated: runs_boat\coast_boat_annotated.jpg
json: runs_boat\alerts.json
```

```
python -m unittest discover -s tests -v
```

```
Ran 4 tests in 0.034s

OK
```

Earlier saved outputs are kept in `runs_coast/`. Run times: about 0.3–0.5 s per
image on CPU. The detector is pre-trained on COCO; it is not trained on WAM-1
data and was not run on the Gazebo frames.

## 9. What this proof does not show

- It does not show a real aircraft flying. No VTOL hardware exists; WAM-1 has
  not flown at all.
- It does not validate the aero model against wind tunnel, VSPAERO or flight
  data. Mass, rotor thrust and gimbal are assumptions (see
  `docs/VTOL_SIM_REPORT.md` sections 2 and 9).
- It does not show a Gazebo motor/propeller model: thrust is applied to
  `base_link` by the Python runner; the rotors spin visually only.
- It does not show a clean pitch-up: at t ≈ 46 s the flaps are saturated and
  chatter between +51.6° and −51.6° on the LR hinge, and the aircraft climbs
  about 9 m while it slows. It lands 0.05 m from the pad centre, but the
  maneuver needs tuning.

## 10. Reproduce from scratch

1. `python vtol_sim/tools/build_meshes.py` (needs trimesh, numpy, fast-simplification).
2. `python -m unittest discover -s vtol_sim/tests -v`.
3. `python vtol_sim/tools/sim_local.py --out vtol_sim/media/local_run.csv`.
4. `cd vtol_sim/gazebo && pixi install && pixi run python ../tools/gz_run.py --out ../media/gz_run.csv --frames ../media/frames`.
5. `python vtol_sim/tools/make_plots.py ...` and `make_video.py ...` as above.
6. `cd vtol_sim/ai && python detect.py --image samples/coast_boat.jpg --out runs_boat && python -m unittest discover -s tests -v`.
