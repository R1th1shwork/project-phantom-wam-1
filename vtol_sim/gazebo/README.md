# Gazebo world and model for WAM-1 VTOL-CR (tail-sitter)

A headless **Gazebo Sim 10.7 (Jetty)** world that holds the WAM-1 v38 airframe
plus the simulation-only tail-sit kit: a rear coaxial rotor pair on a 2-axis
gimbal and four landing pegs on the X-tail. Gazebo does the rigid-body
physics (250 Hz, 4 ms step, gravity, ground contact, joints). Wing + X-tail
aerodynamics, the rear coaxial thrust vectoring and the surface forces are
computed at run time by `../tools/wam1_vtol.py` and applied to `base_link`
with `ApplyLinkWrench` (see `../tools/gz_run.py`).

## Files

| Path | What it is |
|---|---|
| `worlds/wam1_coast.sdf` | Coast test world: sand land (y < 38 m), sea band (y > 38 m), take-off pad at (0, 0), marker posts, two boats, sun and fill lights. The aircraft spawns at `0 0 0.575 0 -1.5708 0` (nose-up, standing on its tail) |
| `models/wam1_vtol/model.sdf` | Aircraft: mass 1.55 kg, inertia, **11 links** (`base_link` + 10 moving/visual links), **10 revolute joints**, meshes, collisions, two cameras |
| `models/wam1_vtol/model.config` | Model metadata (v2, tail-sitter) |
| `models/wam1_vtol/meshes/` | 14 STL meshes built from `assembly_v36/` (private CAD repo) v38/v36 parts, `parts/Flaperon*.stl`, plus the kit parts (gimbal, rotor, tail legs). Moving parts are cut at the real hinge line |
| `models/wam1_vtol/meshes/mesh_report.json` | Source files, triangle counts, bounding boxes, hinge points and hinge axes |
| `pixi.toml` | Conda-forge environment used (gz-sim 10, gz-transport-python, gz-msgs-python, numpy, pillow, ffmpeg) |

## Coordinates

Gazebo uses ENU: x forward, y left, z up, metres. Model origin = CG.
STL millimetres to model metres: `X = (y_stl + 465)/1000`, `Y = -x_stl/1000`,
`Z = (z_stl - 25)/1000` (CG at `y_stl = -465 mm`, `z_stl = 25 mm`).

Standing on the X-tail pegs the body is rotated +90° in pitch (tail down):
the body x axis points up. Spawn z = 0.575 m settles to z = 0.565 m (CG
height = distance from the CG to the four pegs).

**Link poses in SDFormat are relative to the model frame**, not to the parent
link. The gimbal joints are at pivot x = −0.480 m, the upper rotor at
x = −0.505 m and the lower rotor at x = −0.535 m; the joint axes and the
meshes placed in the links give the motion.

## Moving links and joints

| Joint | Type | Child | Axis | Limit |
|---|---|---|---|---|
| `j_flap_ur`, `j_flap_ul`, `j_flap_ll`, `j_flap_lr` | revolute | `flap_*` | diagonal hinge axis from the STL (see table in `../README.md`) | ±0.92 rad |
| `j_aileron_l`, `j_aileron_r` | revolute | `aileron_*` | spanwise hinge axis from the STL | ±0.35 rad |
| `j_gimbal_yaw` | revolute | `gimbal_yaw` | body z, at x = −0.480 m | ±0.42 rad |
| `j_gimbal_tilt` | revolute | `gimbal_tilt` | y, in the yaw link | ±0.42 rad |
| `j_rotor_up`, `j_rotor_bot` | revolute | `rotor_up`, `rotor_bot` | x (shaft) | continuous (visual spin) |

8 `JointPositionController` plugins take targets on
`/model/wam1_vtol/joint/<joint>/cmd_pos`; 2 `JointController` plugins spin the
rotors on `.../cmd_vel`. The gimbal links and the rotors are massless
(0.0001 kg, `gravity=false`): the rotor thrust is applied to `base_link`.

Other collisions: fuselage, wing and tail boxes plus 4 spheres (r = 12 mm) at
the landing pegs (`x = -0.553`, `y = ±0.132`, `z = ±0.120`). Spawn z is on the
planar ground at z = 0, so the ground contact height is the peg length.

Cameras: `chase_camera` (rear quarter, 800x450, 10 Hz) on `base_link` for
TRANSITION / CRUISE / TRANSITION_BACK; `hover_camera` (side view, 800x450,
10 Hz) for the tail-sit phases.

## Rebuild the meshes

```
python ../tools/build_meshes.py
```

Reads the v38 parts in `assembly_v36/` (in our private CAD repo, not in this public repo) and `parts/Flaperon*.stl`
and writes the 14 STL files. Moving parts (`flap_ur`, `flap_ul`, `flap_ll`,
`flap_lr`, `aileron_l`, `aileron_r`) are written in their hinge frame: mesh
origin = hinge point, +X = hinge axis. The fixed kit parts (`gimbal_base`,
`gimbal_yaw`, `gimbal_tilt`, `rotor`, `tail_legs`) are new, simulation only.

## Run

```
cd vtol_sim/gazebo
pixi install
pixi run python ../tools/gz_run.py --out ../media/gz_run.csv --frames ../media/frames
```

The runner starts `gz sim -v 3 -s -r worlds/wam1_coast.sdf` itself with
`GZ_SIM_RESOURCE_PATH=models`, waits for the first poses, flies the full
mission, drives the joints, writes the CSV and camera frames, and stops the
server. On this machine the run took about 138 s of wall time for 68 s of
simulated flight (headless OGRE2 camera rendering at 2 cameras x 10 Hz is the
slow part).

To run the world by hand:

```
GZ_SIM_RESOURCE_PATH=$PWD/models pixi run gz sim -v 3 -s -r $PWD/worlds/wam1_coast.sdf
```

Two worlds with the same name cannot run at the same time; stop a leftover
`gz-sim-main.exe` (Task Manager or `taskkill //F //IM gz-sim-main.exe`) before
a new run.
