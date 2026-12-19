# WAM-1 VTOL-CR — tail-sitter Gazebo simulation (rear coaxial vector unit)

*Converting WAM-1 v38 (pusher, X-tail) into a tail-sitting VTOL in simulation only: the plane stands on its X-tail, takes off vertically, pitches over to wing-borne flight and lands back on its tail. The moving parts are the real v38 control surfaces (4 X-tail flaps, 2 wing flaperons) plus a rear coaxial rotor pair on a 2-axis gimbal at the tail cone.*

Project Phantom · new folder, added 19 Dec 2026 · nothing in the existing repo was changed.

**Status: simulation only. Nothing here is built, printed or flown. The VTOL kit does not exist as hardware.**

---

## ⚡ At a glance

| | |
|---|---|
| 🎯 **Goal** | Show a tail-sitting WAM-1 v38: vertical take-off and landing on its X-tail, with a coaxial rotor pair at the **back**, on a moving 2-axis gimbal, and real moving control surfaces |
| 🧊 **Simulator** | **Gazebo Sim 10.7.0 (Jetty)**, headless, world `wam1_coast` (sand beach, sea band, take-off pad, markers, two boats) |
| ✈️ **Aircraft** | WAM-1 **v38** meshes (from `assembly_v36/` STL exports + `parts/Flaperon*.stl`) + simulation-only tail-sit kit (rear gimbal, two rotors, tail pegs). 1.55 kg, CG 0.565 m above the pad when standing |
| ⚙️ **Physics** | Gazebo: rigid body, gravity, ground contact at 250 Hz (4 ms step). Wing + X-tail aero, rear coaxial thrust, surface forces: Python controller at ~50 Hz through `ApplyLinkWrench` on `base_link` |
| 🔧 **Moving parts** | **10 real revolute joints** with independent meshes: 4 X-tail flaps, 2 wing flaperons, gimbal yaw + tilt, upper + lower rotor (2 rotors spin visually only) |
| 🧮 **Controller** | `tools/wam1_vtol.py`, same code used in a stand-alone 6-DOF RK4 check (`tools/sim_local.py`) |
| ✅ **Result** | Full mission **PASS** in Gazebo: tail-sit take-off, pitch-over, wing-borne cruise, pitch-up back to tail-sit, vertical descent, landing on the tail pegs **0.05 m from the pad centre**. 68.2 s of simulated flight |
| 🎬 **Proof** | [Flight video (0.94 MB)](media/videos/wam1_vtol_gazebo_flight.mp4) · [photos](media/photos) · [telemetry CSV](media/gz_run.csv) · [PROOF.md](docs/PROOF.md) |
| 🤖 **AI** | YOLOv8n image detector in [ai/](ai/README.md) (offline, CPU); detects boats, people and other COCO objects in photos |
| ❌ **Not done** | No hardware, no wind, no ground effect, no prop-wash model, no flight test, no real WAM-1 VTOL |

![WAM-1 VTOL-CR on the pad, standing on its tail](media/photos/00_on_pad_tail_sit.jpg)

## 🔧 What moves (real joints in `model.sdf`)

Every moving part is its own link with a mesh cut from the v38 STL at the real hinge line, driven by a Gazebo `JointPositionController` (or `JointController` for the rotors). The runner sends joint targets through `/model/wam1_vtol/joint/<joint>/cmd_pos` at 50 Hz; Gazebo moves the link and publishes its pose. The aero model reads the same angles.

| Part | Link / joint | Hinge axis (body frame) | Joint range | Command |
|---|---|---|---|---|
| X-tail flap UR | `flap_ur` / `j_flap_ur` | (0, −0.7071, 0.7071), at (−0.445, −0.0658, 0.0534) | ±0.92 rad (±52.7°) | `de − dr` |
| X-tail flap UL | `flap_ul` / `j_flap_ul` | (0, 0.7071, 0.7071), at (−0.445, +0.0658, 0.0534) | ±0.92 rad | `de + dr` |
| X-tail flap LL | `flap_ll` / `j_flap_ll` | (0, 0.7071, −0.7071), at (−0.445, +0.0658, −0.0781) | ±0.92 rad | `−de + dr` |
| X-tail flap LR | `flap_lr` / `j_flap_lr` | (0, −0.7071, −0.7071), at (−0.445, −0.0658, −0.0781) | ±0.92 rad | `−de − dr` |
| Wing flaperon left | `aileron_l` / `j_aileron_l` | (0, −0.9992, −0.0399), at (−0.071, +0.231, 0.0254) | ±0.35 rad (±20°) | `+da` |
| Wing flaperon right | `aileron_r` / `j_aileron_r` | (0, −0.9992, 0.0399), at (−0.071, −0.231, 0.0254) | ±0.35 rad | `−da` |
| Gimbal yaw yoke | `gimbal_yaw` / `j_gimbal_yaw` | body z, at pivot x = −0.480 m | ±0.42 rad (±24°) | `dy` (controller limit 0.38 rad) |
| Gimbal tilt + motor pod | `gimbal_tilt` / `j_gimbal_tilt` | y (child of the yaw link) | ±0.42 rad | `dp` (controller limit 0.38 rad) |
| Upper rotor (orange) | `rotor_up` / `j_rotor_up` | x, disc plane x = −0.505 m | continuous | spin visual only |
| Lower rotor (grey) | `rotor_bot` / `j_rotor_bot` | x, disc plane x = −0.535 m | continuous | spin visual only |

`de` (elevator) and `dr` (rudder) each saturate at ±0.45 rad (±25.8°), `da` at ±0.35 rad (±20°). Thrust axis of the gimbal: `a = Rz(dy)·Ry(−dp)·x`; the controller sets `dp = asin(az)`, `dy = atan2(ay, ax)`. Joint chain: `base_link → j_gimbal_yaw → j_gimbal_tilt → j_rotor_up / j_rotor_bot`.

The thrust force itself is computed in Python and applied to `base_link` with `ApplyLinkWrench` (`tools/gz_run.py`); the rotors are visual. See "Honest limits".

## 🎞️ Media

| File | What it shows |
|---|---|
| [media/videos/wam1_vtol_gazebo_flight.mp4](media/videos/wam1_vtol_gazebo_flight.mp4) | Full 70.5 s flight (800x450, 10 fps, H.264, 0.94 MB, 705 frames). Two cameras on the aircraft: hover camera (side view) while it stands on its tail, chase camera (rear quarter) in wing-borne flight, with live telemetry overlay |
| [media/photos/00_on_pad_tail_sit.jpg](media/photos/00_on_pad_tail_sit.jpg) | On the pad, standing on the X-tail pegs |
| [media/photos/01_coaxial_liftoff.jpg](media/photos/01_coaxial_liftoff.jpg) | Coaxial lift-off, body vertical |
| [media/photos/02_tail_sit_hover.jpg](media/photos/02_tail_sit_hover.jpg) | Tail-sit hover at 20 m |
| [media/photos/03_pitch_over.jpg](media/photos/03_pitch_over.jpg) | Pitch-over from tail-sit to wing-borne flight |
| [media/photos/04_cruise_wing_borne.jpg](media/photos/04_cruise_wing_borne.jpg) | Wing-borne cruise, flaps and flaperons moving, rear rotor pushing |
| [media/photos/05_pitch_up_gimbal.jpg](media/photos/05_pitch_up_gimbal.jpg) | Pitch-up from wing-borne flight back to the tail-sit |
| [media/photos/06_hover_return.jpg](media/photos/06_hover_return.jpg) | Tail-sit hover return to the pad |
| [media/photos/07_vertical_descent.jpg](media/photos/07_vertical_descent.jpg) | Vertical descent over the pad |
| [media/photos/08_landed_tail_pegs.jpg](media/photos/08_landed_tail_pegs.jpg) | Landed on the X-tail pegs |
| [media/photos/flight_profile_gazebo.png](media/photos/flight_profile_gazebo.png) | Altitude/airspeed, body tilt and gimbal, thrusts (upper/lower), attitude, surface hinge angles, vertical speed and angle of attack |
| [media/photos/mission_map_gazebo.png](media/photos/mission_map_gazebo.png) | Top-down track against the planned waypoint course (land / sea), and altitude profile |
| [media/gz_run.csv](media/gz_run.csv) | Gazebo telemetry, 20 Hz, 1404 rows (position, attitude, thrusts, actuator angles, phase) |
| [media/local_run.csv](media/local_run.csv) | Stand-alone 6-DOF check telemetry (no Gazebo), same controller, 1363 rows |

## 📊 What the Gazebo run did

Mission time line (from `media/gz_run.csv`, `t` = simulated seconds):

| Phase | Time | What happens |
|---|---|---|
| IDLE | 0.0 – 1.0 s | stands on the X-tail pegs at (0, 0), z = 0.565 m, rotors off |
| TAKEOFF | 1.0 – 11.3 s | rear coaxial pair lifts straight up: z 0.57 → 19.7 m, max climb 2.0 m/s, peak thrust 22.6 N (T/W 1.49) |
| HOLD | 11.4 – 12.8 s | tail-sit hover at 20 m, thrust 14.5 N |
| TRANSITION | 12.9 – 21.8 s | pitches over (body tilt 0° = on tail, 90° = level; reaches 78° in this phase), wing takes the load, speed to 16.2 m/s, altitude 19.6 – 25.8 m |
| CRUISE | 21.9 – 43.0 s | wing-borne waypoint flight: mean airspeed 16.76 m/s, altitude 20.1 – 26.6 m, max roll 31.5°, mean pitch 6.1°, mean rear thrust 1.56 N, X-tail flap ±3.5°, flaperon command ±10.7° |
| TRANSITION_BACK | 43.1 – 50.5 s | pitches up to the tail-sit: speed 17.5 → 3.0 m/s, altitude climbs 21.1 → 30.4 m, gimbal vectors the rear pair, peak thrust 15.0 N |
| HOVER_RETURN | 50.5 – 51.5 s | tail-sit hover over the pad |
| DESCENT | 51.6 – 66.2 s | vertical descent at up to 2.0 m/s, z 27.4 → 0.60 m |
| LANDED / DONE | 66.2 – 70.2 s | touchdown at (−0.02, −0.05) m = **0.05 m from the pad centre**, z = 0.565 m, motors off |

Other numbers from the same run: max logged airspeed 17.49 m/s, gimbal pitch max |13.4°|, gimbal yaw max |7.1°|, 705 camera frames (378 chase, 327 hover), wall time 137.8 s.

### About the ±51.6° flap spike at t ≈ 46 s

In the flight-profile plot the LR X-tail flap hinge (orange) shows a sharp spike to **+51.6° and −51.6°** between 45.8 and 46.7 s, flipping sign from one 50 ms step to the next. Checked against the CSV: at those rows `de = dr = ±25.78°` (both commands at their ±0.45 rad limit), and `LR = −de − dr = ∓51.57° = ∓0.90 rad`. The joint limit is ±0.92 rad (52.7°), so the flap is not clipped by the joint; the spike is the hinge angle at the command limit. The flaperon line `da` (green) never passes 10.7°. The fast sign flip is controller chattering while the surfaces are saturated during the pitch-up — the same rough edge listed below.

## 🔍 What is simulated, what is assumed

| Item | Value | Where it comes from |
|---|---|---|
| Airframe geometry | WAM-1 v38 STL parts | `assembly_v36/` (repo root), v38 FreeCAD assembly |
| Fuse mass | 1.29 kg (build C) | `WAM1_Simulation_Report/` (13 Dec 2026) |
| CG height standing | 0.565 m above the pad (4 pegs at body x = −0.565 m) | geometry |
| Wing | S = 0.1346 m², b = 0.994 m, MAC 0.1451 m, CL0 0.32, CLa 5.44, CD0 0.04, k 0.049, CLmax 1.25 | same report |
| X-tail | 4 fins with 4 hinged flaps, S_h = S_v = 0.0282 m², CLa_t 3.2 | derived from v34/v36 fin geometry |
| Flaperons | 2 hinged surfaces, S_a = 0.0151 m² each, CLa_a 2.2 | derived from v38 wing parts |
| **VTOL kit mass** | **0.26 kg → total 1.55 kg** | **assumed** (two 10x4.7 props, two motors, gimbal, ESC, battery margin). Not weighed |
| **Coaxial rotor** | 2 x 10x4.7, 14 N max each (28 N total), torque/thrust kQ = 0.03 m, mounted at the tail cone (pivot x = −0.480 m, disc planes −0.505 / −0.535 m) | **assumed** for this simulation, sized for T/W about 1.5 |
| Gimbal range | ±0.38 rad (±22°) tilt and yaw (joint limit ±0.42 rad) | simulation choice for the controller |
| Inertia | Ixx 0.072, Iyy 0.108, Izz 0.180 kg·m² | estimated for 1.55 kg airframe |

**Honest limits:**
- This is a **simple analytical aerodynamic model** (wing + X-tail + flaperons + rate damping), not VSPAERO / CFD. No propeller slipstream, no ground effect, no wind, no turbulence, no rotor-to-wing or rotor-to-tail interaction, no flexible structure.
- The rotor and gimbal are **not hardware**. The kit mass and rotor performance are guesses. Real motors, ESCs, battery and gimbal could easily double the kit mass; the climb margin (T/W 1.49) is then gone.
- **Thrust comes from the Python script, not from Gazebo propeller physics.** The force is applied on `base_link` with `ApplyLinkWrench`; it is not self-propelled by a motor model. The two rotor links spin visually, slower than real (visual only).
- The controller runs on the PC over `gz-transport`; it is **not flight code** and has never run on a flight controller.
- **Known rough edge — the pitch-up (TRANSITION_BACK) is not clean.** Angle of attack passes 60° for about 2 s, the aircraft climbs about 9 m (21 → 30 m) while it slows, and near t = 46 s the X-tail flaps sit at their ±25.8° command limit and chatter (see the ±51.6° LR spike). It still reaches the tail-sit and lands on the pad, but this maneuver needs tuning.
- **Not built or flown.** WAM-1 as designed is still a conventional fixed-wing pusher plane and has not flown yet.

## 📁 Folder map

```
vtol_sim/
  README.md                  this file
  requirements.txt           Python packages for tools, plots, video, AI
  gazebo/
    README.md                world, model and how to rebuild / run
    pixi.toml                conda-forge env (gz-sim 10, gz-transport-python, gz-msgs-python)
    worlds/wam1_coast.sdf    coast test world
    models/wam1_vtol/        model.sdf, model.config, meshes/ (14 STL + mesh_report.json)
  tools/
    build_meshes.py          v38 STL parts -> Gazebo meshes (moving parts in hinge frames) + mesh_report.json
    wam1_vtol.py             aero + propulsion + controller (shared by both runners)
    sim_local.py             stand-alone 6-DOF RK4 check (no Gazebo)
    gz_run.py                Gazebo runner: closes the loop, drives joints, saves CSV + camera frames
    make_plots.py            flight profile and mission map plots from a CSV
    make_video.py            telemetry overlay video and still photos
  ai/                        YOLOv8n image detector (detect.py, model, samples, tests, proof runs)
  media/
    photos/                  9 overlay photos (00..08), plots
    videos/                  flight MP4 + thumbnail
    gz_run.csv               Gazebo telemetry (20 Hz)
    local_run.csv            stand-alone check telemetry
  docs/
    VTOL_SIM_REPORT.md       full engineering report (design, model, controller, results, limits)
    PROOF.md                 commands, raw outputs, media index
  tests/
    test_vtol.py             14 unit tests: frames, aero, surfaces, thrust vector, controller
```

The rendered camera frames (`media/frames/`, 705 JPEGs + `frames.csv`) are kept out of the repo; regenerate them with `gz_run.py`.

## 🚀 How to run

Full steps are in [docs/PROOF.md](docs/PROOF.md) and [gazebo/README.md](gazebo/README.md). Short version:

```
# 1. Stand-alone check (any Python with numpy)
python vtol_sim/tools/sim_local.py --out vtol_sim/media/local_run.csv

# 2. Unit tests
python -m unittest discover -s vtol_sim/tests -v

# 3. Gazebo run (needs the pixi env in vtol_sim/gazebo)
cd vtol_sim/gazebo
pixi install
pixi run python ../tools/gz_run.py --out ../media/gz_run.csv --frames ../media/frames

# 4. Plots and video
python ../tools/make_plots.py --csv ../media/gz_run.csv --out-dir ../media/photos --tag gazebo
python ../tools/make_video.py --frames ../media/frames --csv ../media/gz_run.csv \
    --video ../media/videos/wam1_vtol_gazebo_flight.mp4 --photos ../media/photos

# 5. AI detector
cd ../ai && python detect.py --image samples/coast_boat.jpg --out runs_boat
python -m unittest discover -s tests -v
```

## 🤖 AI image detector (inside this folder)

`ai/` holds the same offline YOLOv8n detector built earlier for Project Phantom: it finds boats, people, cars, birds and 76 other COCO classes in a photo, draws boxes and writes `alerts.json`. It is pre-trained (not on WAM-1 data), it does not detect oil or gas, and it was not run on live flight video — it is the on-board "eye" part of the concept. Details: [ai/README.md](ai/README.md), proof: [docs/PROOF.md](docs/PROOF.md).

## 🧭 What is next

- Weigh the real kit (motors, props, ESC, gimbal, battery) and put the measured mass into `Params` and `model.sdf`.
- Compare the simple aero model against VSPAERO runs of the v38 before trusting the transition numbers.
- Tune the pitch-up (TRANSITION_BACK): remove the flap chatter at the ±25.8° limit, limit the angle of attack and the climb.
- Add wind, ground effect and prop slipstream to the Gazebo world.
- Only after that: consider whether a real tail-sitting coaxial VTOL kit for WAM-1 makes sense.
