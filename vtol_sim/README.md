# WAM-1 VTOL-CR — Gazebo simulation (coaxial thrust-vectored VTOL)

*Converting WAM-1 v38 (pusher, X-tail) into a VTOL in simulation only: one coaxial counter-rotating rotor pair on a 2-axis gimbal above the wing centre.*

Project Phantom · new folder, added 19 Dec 2026 · nothing in the existing repo was changed.

**Status: simulation only. Nothing here is built, printed or flown. The VTOL kit does not exist as hardware.**

---

## ⚡ At a glance

| | |
|---|---|
| 🎯 **Goal** | Show that the WAM-1 v38 airframe can take off and land vertically with a coaxial thrust-vectored rotor, then fly wing-borne as a normal pusher plane |
| 🧊 **Simulator** | **Gazebo Sim 10.7.0 (Jetty)**, headless, world `wam1_coast` (sand beach, sea band, take-off pad, markers, two boats) |
| ✈️ **Aircraft** | WAM-1 **v38** meshes (from `assembly_v36/` STL exports) + simulation-only VTOL kit (blue mast, orange upper rotor, grey lower rotor) |
| ⚙️ **Physics** | Gazebo: rigid body, gravity, ground contact at 250 Hz (4 ms step). Wing + X-tail aero, coaxial vectoring, pusher and surfaces: Python controller at ~50 Hz through `ApplyLinkWrench` |
| 🧮 **Controller** | `tools/wam1_vtol.py`, same code used in a stand-alone 6-DOF RK4 check (`tools/sim_local.py`) |
| ✅ **Result** | Full mission **PASS** in Gazebo: take-off, transition, wing-borne cruise, transition back, hover return, vertical landing **0.55 m from the pad centre**. 94.7 s of simulated flight |
| 🎬 **Proof** | [Flight video (1.0 MB)](media/videos/wam1_vtol_gazebo_flight.mp4) · [photos](media/photos) · [telemetry CSV](media/gz_run.csv) · [PROOF.md](docs/PROOF.md) |
| 🤖 **AI** | YOLOv8n image detector in [ai/](ai/README.md) (offline, CPU); detects boats, people and other COCO objects in photos |
| ❌ **Not done** | No hardware, no wind, no ground effect, no prop-wash model, no flight test, no real WAM-1 VTOL |

![WAM-1 VTOL-CR on take-off](media/photos/01_takeoff_hover.jpg)

## 🎞️ Media

| File | What it shows |
|---|---|
| [media/videos/wam1_vtol_gazebo_flight.mp4](media/videos/wam1_vtol_gazebo_flight.mp4) | Full 96.7 s flight from the chase camera on the aircraft, with live telemetry overlay (800x450, 10 fps, H.264, 1.0 MB) |
| [media/photos/01_takeoff_hover.jpg](media/photos/01_takeoff_hover.jpg) | Coaxial take-off, vertical climb |
| [media/photos/02_transition.jpg](media/photos/02_transition.jpg) | Start of transition to wing-borne flight |
| [media/photos/03_cruise.jpg](media/photos/03_cruise.jpg) | Wing-borne cruise over the coast |
| [media/photos/04_transition_back.jpg](media/photos/04_transition_back.jpg) | Transition back, rotor vectoring to slow down |
| [media/photos/05_hover_return.jpg](media/photos/05_hover_return.jpg) | Hover return toward the pad |
| [media/photos/06_descent.jpg](media/photos/06_descent.jpg) | Vertical descent over the pad |
| [media/photos/flight_profile_gazebo.png](media/photos/flight_profile_gazebo.png) | Altitude, airspeed, rotor tilt, thrusts, attitude, surface angles, vertical speed |
| [media/photos/mission_map_gazebo.png](media/photos/mission_map_gazebo.png) | Top-down track against the planned waypoint course (land / sea), and altitude profile |
| [media/gz_run.csv](media/gz_run.csv) | Gazebo telemetry, 20 Hz (position, attitude, thrusts, actuator commands, phase) |
| [media/local_run.csv](media/local_run.csv) | Stand-alone 6-DOF check telemetry (no Gazebo), same controller |

## 📊 What the Gazebo run did

Mission time line (from `media/gz_run.csv`, `t` = simulated seconds):

| Phase | Time | What happens |
|---|---|---|
| IDLE | 0.0 – 1.2 s | aircraft sits on the pad at (0, 0) |
| TAKEOFF | 1.2 – 10.5 s | coaxial rotor lifts straight up to 17.4 m, climb rate up to 2.0 m/s, peak thrust 22.7 N (T/W 1.49) |
| HOLD | 10.5 – 12.5 s | hover at 18 m, thrust 15.2 N = weight |
| TRANSITION | 12.5 – 20.5 s | tilts forward, wing takes the load, pusher speeds up to 14.4 m/s, altitude held at 18 m |
| CRUISE | 20.5 – 39.9 s | wing-borne waypoint flight: mean airspeed 16.5 m/s, altitude 18.0 – 27.5 m, max roll 36.8°, mean pitch 9.3°, mean pusher thrust 1.39 N, mean rotor thrust 1.81 N |
| TRANSITION_BACK | 39.9 – 45.9 s | pusher off, rotor vectors back (up to 120° tilt, -25° side) to brake from about 20 m/s |
| HOVER_RETURN | 45.9 – 73.5 s | quad-style hover flight back to the pad, up to 16.7 N rotor thrust |
| DESCENT | 73.5 – 92.7 s | vertical descent at 1.24 m/s over the pad, xy stays within 0.4 m |
| LANDED / DONE | 92.7 – 94.7 s | touchdown at (-0.40, -0.38) m = **0.55 m from pad centre**, motors off |

Other numbers from the same run: max logged airspeed 20.05 m/s, min z 0.069 m, 967 chase-camera frames.

## 🔍 What is simulated, what is assumed

| Item | Value | Where it comes from |
|---|---|---|
| Airframe geometry | WAM-1 v38 STL parts | `assembly_v36/` (repo root), v38 FreeCAD assembly |
| Fuse mass | 1.29 kg (build C) | `WAM1_Simulation_Report/` (13 Dec 2026) |
| CG | y_stl = -465 mm, z_stl = 25 mm | same report |
| Wing | S = 0.1346 m², b = 0.994 m, MAC 0.1451 m, CL0 0.32, CLa 5.44, CD0 0.04, k 0.049, CLmax 1.25 | same report |
| Pusher | A2212 ~1000KV, 8x6, 8.86 N static, thrust fades to zero at 28 m/s | same report (904 g static) |
| X-tail | 4 fins, S_h = S_v = 0.0282 m², CLa_t 3.2, CLa_v 2.6 | derived from v34 fin geometry |
| **VTOL kit mass** | **0.26 kg → total 1.55 kg** | **assumed** (two 10x4.7 props, two motors, gimbal, mast, ESC, battery margin). Not weighed |
| **Coaxial rotor** | 2 x 10x4.7, 14 N max each (28 N total), torque/thrust kQ = 0.03 m, mast 100 mm above CG | **assumed** for this simulation, sized for T/W about 1.5 |
| Gimbal range | tilt 0 – 120° (90° = straight up), side vector ±25° | simulation choice for the controller |
| Inertia | Ixx 0.072, Iyy 0.108, Izz 0.180 kg·m² | estimated for 1.55 kg airframe |

**Honest limits:**
- This is a **simple analytical aerodynamic model** (wing + X-tail + rate damping), not VSPAERO / CFD. No propeller slipstream, no ground effect, no wind, no turbulence, no rotor-to-wing interaction, no flexible structure.
- The rotor and gimbal are **not hardware**. The kit mass and rotor performance are guesses. Real motors, ESCs, battery and gimbal could easily double the kit mass; the climb margin (T/W 1.49) is then gone.
- The controller runs on the PC over `gz-transport`; it is **not** flight code and has never run on a flight controller.
- **Known rough edge:** the back-transition gives only gentle braking, so the aircraft overshoots the pad to about (-70, -26) m, then returns in hover (tail-first for part of the way, at about 3.5 m/s). It lands on the pad, but this part needs tuning.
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
    models/wam1_vtol/        model.sdf, model.config, meshes/ (8 STL), mesh_report.json
  tools/
    build_meshes.py          v38 STL parts -> Gazebo meshes + mesh_report.json
    wam1_vtol.py             aero + propulsion + controller (shared by both runners)
    sim_local.py             stand-alone 6-DOF RK4 check (no Gazebo)
    gz_run.py                Gazebo runner: closes the loop, saves CSV + camera frames
    make_plots.py            flight profile and mission map plots from a CSV
    make_video.py            telemetry overlay video and still photos
  ai/                        YOLOv8n image detector (detect.py, model, samples, tests, proof runs)
  media/
    photos/                  overlay photos, plots
    videos/                  flight MP4 + thumbnail
    gz_run.csv               Gazebo telemetry (20 Hz)
    local_run.csv            stand-alone check telemetry
  docs/
    VTOL_SIM_REPORT.md       full engineering report (design, model, controller, results, limits)
    PROOF.md                 commands, raw outputs, media index
  tests/
    test_vtol.py             9 unit tests: frames, aero, rotor, coaxial yaw, pusher, controller
```

The rendered camera frames (`media/frames/`, 967 JPEGs) are kept out of the repo; regenerate them with `gz_run.py`.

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
- Tune the back-transition braking and hover return (remove the 70 m overshoot).
- Add wind and ground effect to the Gazebo world.
- Only after that: consider whether a real coaxial VTOL kit for WAM-1 makes sense.
