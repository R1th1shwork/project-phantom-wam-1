# Gazebo world and model for WAM-1 VTOL-CR

A headless **Gazebo Sim 10.7 (Jetty)** world that holds the WAM-1 v38 airframe
plus the simulation-only coaxial thrust-vector kit. Gazebo does the rigid-body
physics (250 Hz, 4 ms step, gravity, ground contact). Wing + X-tail
aerodynamics, the coaxial rotor vectoring, the pusher and the control surfaces
are computed at run time by `../tools/wam1_vtol.py` and applied to `base_link`
with `ApplyLinkWrench` (see `../tools/gz_run.py`).

## Files

| Path | What it is |
|---|---|
| `worlds/wam1_coast.sdf` | Coast test world: sand land (y < 38 m), sea band (y > 38 m), take-off pad at (0, 0), six marker posts, two boats, sun and fill lights |
| `models/wam1_vtol/model.sdf` | Aircraft: mass 1.55 kg, inertia, meshes, two box collisions (belly + wing), chase camera (960x540, 15 Hz) |
| `models/wam1_vtol/meshes/` | STL meshes built from `assembly_v36/` v38/v36 parts plus three VTOL kit parts (mast, upper rotor, lower rotor) |
| `meshes/mesh_report.json` | Source files, triangle counts and bounding boxes |
| `pixi.toml` | Conda-forge environment used (gz-sim 10, gz-transport-python, gz-msgs-python, numpy, pillow, ffmpeg) |

## Coordinates

Gazebo uses ENU: x forward, y left, z up, metres. Model origin = CG.
STL millimetres to model metres: `X = (y_stl + 465)/1000`, `Y = -x_stl/1000`,
`Z = (z_stl - 25)/1000` (CG at `y_stl = -465 mm`, `z_stl = 25 mm`).

## Rebuild the meshes

```
python ../tools/build_meshes.py
```

Reads the v38 parts in `assembly_v36/` (repo root) and writes the 8 STL files.

## Run

```
cd vtol_sim/gazebo
pixi install
pixi run python ../tools/gz_run.py --out ../media/gz_run.csv --frames ../media/frames
```

The runner starts `gz sim -v 3 -s -r worlds/wam1_coast.sdf` itself with
`GZ_SIM_RESOURCE_PATH=models`, waits for the first poses, flies the full
mission, writes the CSV and camera frames, and stops the server. On this
machine the run took about 9 minutes of wall time for 96 s of simulated flight
(headless OGRE2 camera rendering is the slow part).

To run the world by hand:

```
GZ_SIM_RESOURCE_PATH=$PWD/models pixi run gz sim -v 3 -s -r $PWD/worlds/wam1_coast.sdf
```
