# WAM-1 VTOL-CR — proof of run and media index

Everything below was run on this machine on 19 Dec 2026. Commands are shown
with the outputs that were actually printed. Nothing in the existing repo was
modified; this whole `vtol_sim/` folder is new.

## 1. Tools and environment

| Tool | Version / note |
|---|---|
| Gazebo Sim | **10.7.0 (Jetty)**, conda-forge via pixi, headless (`gz sim -v 3 -s -r`) |
| gz-transport / gz-msgs Python | 15.2.1 / 12.1.0, inside the same pixi env (`gazebo/pixi.toml`) |
| Python (tools, plots, video, AI) | Python 3.14, numpy, pillow, matplotlib, imageio-ffmpeg, onnxruntime |
| World | `gazebo/worlds/wam1_coast.sdf`, world name `wam1_coast`, 250 Hz physics |
| Model | `gazebo/models/wam1_vtol/model.sdf`, meshes rebuilt from `assembly_v36/` v38 STLs |
| Camera | chase camera on the aircraft, 800x450, 10 Hz, OGRE2 headless |

## 2. Meshes and model

```
python vtol_sim/tools/build_meshes.py
```

Produces 8 STL files in `gazebo/models/wam1_vtol/meshes/` (4.8 MB total) and
`mesh_report.json`: faces out 28 000 (fuselage), 24 000 (wing), 16 000–24 000
(tail), small VTOL kit parts 130 / 72 / 72 faces (mast, upper rotor, lower
rotor). Bounding boxes confirm the frame conversion: nose at x = +0.276 m,
tail at x = -0.486 m, wing from y = -0.498 to +0.498 m.

## 3. Unit tests

```
python -m unittest discover -s vtol_sim/tests -v
```

```
Ran 9 tests in 0.199s

OK
```

Covers quaternion/euler round trip, wing lift and drag vs angle of attack,
aileron roll moment, rotor axis and side-vector signs, hover thrust = weight,
coaxial differential yaw torque, pusher thrust vs airspeed, take-off thrust
after idle, coaxial yaw command sign.

## 4. Stand-alone 6-DOF check (no Gazebo)

```
python vtol_sim/tools/sim_local.py --out vtol_sim/media/local_run.csv
```

```
local 6-DOF run: 1890 rows, t_done=94.46000000001142, wall 34.6s
max speed 20.06 m/s, min z 0.070 m, final phase DONE
phase timeline: IDLE@0.0s -> TAKEOFF@1.0s -> HOLD@10.3s -> TRANSITION@12.3s -> CRUISE@20.2s -> TRANSITION_BACK@39.6s -> HOVER_RETURN@45.6s -> DESCENT@73.4s -> LANDED@92.5s
cruise: mean V 16.46 m/s, alt 18.0..27.5 m, max |roll| 36.8 deg, mean |pitch| 9.3 deg, mean T pusher 1.40 N, mean T rotor 1.79 N
descent: max |vz| 1.24 m/s, final z 0.070 m, final xy (-0.40, -0.38)
csv: vtol_sim/media/local_run.csv
RESULT: PASS
```

## 5. Gazebo run

```
cd vtol_sim/gazebo
pixi run python ../tools/gz_run.py --out ../media/gz_run.csv --frames ../media/frames
```

Raw console output of the run used for the video and plots:

```
started gz sim pid 10852; log ...\vtol_sim\media\gz_server.log
subscribe pose=True camera=True
connected: sim time 0.53 s, spawn z 0.069 m, camera frames 4
  t= 10.0s TAKEOFF         x=   0.8 y=  -0.0 z= 16.9 V= 1.5 (wall    10s)
  t= 20.0s TRANSITION      x=  50.6 y=  -0.0 z= 18.0 V=13.8 (wall    32s)
  t= 30.0s CRUISE          x= 155.8 y=  79.2 z= 25.9 V=16.9 (wall    72s)
  t= 40.0s TRANSITION_BACK x=  23.2 y=  64.4 z= 27.5 V=17.4 (wall   139s)
  t= 50.0s HOVER_RETURN    x= -69.3 y= -25.7 z= 23.0 V= 1.2 (wall   261s)
  t= 60.0s HOVER_RETURN    x= -43.8 y=  -2.3 z= 22.4 V= 3.7 (wall   428s)
  t= 70.0s HOVER_RETURN    x=  -9.8 y=  -0.5 z= 22.3 V= 3.4 (wall   591s)
  t= 80.0s DESCENT         x=  -0.3 y=  -0.3 z= 14.4 V= 1.2 (wall   751s)
  t= 90.0s DESCENT         x=  -0.3 y=  -0.3 z=  2.1 V= 1.2 (wall   942s)
gazebo run: 1934 rows, 967 frames, t_done=94.66, final phase DONE, wall 1071.0s, status done
max speed 20.05 m/s, min z 0.069 m
phase timeline: IDLE@0.0s -> TAKEOFF@1.2s -> HOLD@10.5s -> TRANSITION@12.5s -> CRUISE@20.5s -> TRANSITION_BACK@39.9s -> HOVER_RETURN@45.9s -> DESCENT@73.5s -> LANDED@92.7s -> DONE@94.7s
cruise: mean V 16.47 m/s, alt 18.0..27.5 m, max |roll| 36.8 deg, mean |pitch| 9.3 deg, mean T pusher 1.39 N, mean T rotor 1.81 N
final: x -0.40 y -0.38 z 0.070 m, xy distance to pad 0.55 m
csv: ...\vtol_sim\media\gz_run.csv
RESULT: PASS
```

Notes on the Gazebo log:
- The world ran headless; the only render message is the harmless
  `Ogre2Camera::SetVisibilityMask: Mask bits c0000000 are set but will be ignored`.
- Wall time was 1071 s for 94.7 s of flight (rendering 967 camera frames in
  software is the slow part).
- Two earlier runs are not the proof: the first had a slow controller clock
  (see report section 7), the second was stopped by an old 600 s wall limit
  during descent. The run above is the first complete, time-synced run.
- The early `max speed 50.35 m/s` from the very first run was a per-tick pose
  difference spike during ground release; the runner now reports the maximum
  of the logged 20 Hz airspeed (20.05 m/s). No logged row is above 20.3 m/s.

### Gazebo telemetry summary (from `media/gz_run.csv`)

```
timeline: IDLE@0.0(1.2s) -> TAKEOFF@1.2(9.2s) -> HOLD@10.5(2.0s) -> TRANSITION@12.5(8.0s)
          -> CRUISE@20.5(19.4s) -> TRANSITION_BACK@39.9(6.0s) -> HOVER_RETURN@45.9(27.6s)
          -> DESCENT@73.5(19.2s) -> LANDED@92.7(2.0s) -> DONE@94.7(2.0s)
TAKEOFF          d= 9.2s z 0.1..17.4  vz 0.00..2.04  Tmax 22.7 N
HOLD             d= 2.0s z 17.5..18.0 vz 0.00..0.97  Tmax 15.1 N
TRANSITION       d= 7.9s z 17.9..18.0 Vmax 14.4    Tmax 18.6 N
TRANSITION_BACK  d= 5.9s z 25.6..27.5 Vmax 20.1    Tmax  4.2 N  tilt 0.9..120.0  phi -25.0..-13.2
HOVER_RETURN     d=27.6s z 22.0..26.1 Vmax 13.3    Tmax 16.7 N  |pitch|max 25.7  |roll|max 9.6
DESCENT          d=19.2s z 0.1..22.0  vz -1.24..-0.08 Tmax 16.3 N
LANDED           d= 2.0s z 0.1         motors off
final: x -0.40 y -0.38 z 0.070 m  ->  0.55 m from pad centre
```

## 6. Plots, photos and video

```
python vtol_sim/tools/make_plots.py --csv vtol_sim/media/gz_run.csv --out-dir vtol_sim/media/photos --tag gazebo
python vtol_sim/tools/make_video.py --frames vtol_sim/media/frames --csv vtol_sim/media/gz_run.csv \
    --video vtol_sim/media/videos/wam1_vtol_gazebo_flight.mp4 --photos vtol_sim/media/photos --fps 10
```

Video file (checked with `imageio_ffmpeg.read_frames`): H.264, yuv420p,
800x450, 10 fps, 96.7 s, 1.06 MB, 967 frames.

| Media file | Size | What it is |
|---|---|---|
| `media/videos/wam1_vtol_gazebo_flight.mp4` | 1.06 MB | full flight, chase camera + telemetry overlay |
| `media/videos/video_thumbnail.jpg` | 40 KB | last video frame (landed) |
| `media/photos/01_takeoff_hover.jpg` | 48 KB | t = 2.64 s, coaxial take-off |
| `media/photos/02_transition.jpg` | 48 KB | transition start |
| `media/photos/03_cruise.jpg` | 46 KB | wing-borne cruise |
| `media/photos/04_transition_back.jpg` | 47 KB | back-transition |
| `media/photos/05_hover_return.jpg` | 41 KB | hover return |
| `media/photos/06_descent.jpg` | 39 KB | vertical descent |
| `media/photos/flight_profile_gazebo.png` | 237–241 KB | 6-panel telemetry plot |
| `media/photos/mission_map_gazebo.png` | 112 KB | top-down track + altitude profile |
| `media/gz_run.csv` | 780 KB | Gazebo telemetry, 1934 rows at 20 Hz |
| `media/local_run.csv` | 708 KB | stand-alone check telemetry, 1890 rows at 20 Hz |
| `media/frames/` | 19 MB, 967 JPEGs | raw camera frames (local only, not in the repo) |
| `media/gz_server.log` | 6.5 KB | Gazebo server log of the proof run |

The photos were visually checked after generation (aircraft visible with the
blue mast, orange upper rotor and grey lower rotor; overlay text readable).

## 7. AI image detector (`vtol_sim/ai/`)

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

Earlier saved outputs are kept in `runs_coast/` (`coast_crop_annotated.jpg`,
`coast_test_annotated.jpg`, `alerts.json`). Run times: about 0.3–0.5 s per
image on CPU. The detector is pre-trained on COCO; it is not trained on WAM-1
data and was not run on the Gazebo frames.

## 8. What this proof does not show

- It does not show a real aircraft flying. No VTOL hardware exists; WAM-1 has
  not flown at all.
- It does not validate the aero model against wind tunnel, VSPAERO or flight
  data. Mass, rotor thrust and gimbal are assumptions (see
  `docs/VTOL_SIM_REPORT.md` section 2 and 8).
- It does not show a clean back-transition: the aircraft overshoots the pad to
  about (-70, -26) m and comes back in hover. It lands 0.55 m from pad centre,
  but the maneuver needs tuning before anyone should copy it.

## 9. Reproduce from scratch

1. `python vtol_sim/tools/build_meshes.py` (needs trimesh, numpy, fast-simplification).
2. `python -m unittest discover -s vtol_sim/tests -v`.
3. `python vtol_sim/tools/sim_local.py --out vtol_sim/media/local_run.csv`.
4. `cd vtol_sim/gazebo && pixi install && pixi run python ../tools/gz_run.py --out ../media/gz_run.csv --frames ../media/frames`.
5. `python vtol_sim/tools/make_plots.py ...` and `make_video.py ...` as above.
6. `cd vtol_sim/ai && python detect.py --image samples/coast_boat.jpg --out runs_boat && python -m unittest discover -s tests -v`.
