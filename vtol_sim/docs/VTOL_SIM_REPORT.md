# WAM-1 VTOL-CR — simulation report (tail-sitter, rear coaxial vector unit)

*Project Phantom · 19 Dec 2026 · simulation only, nothing built or flown*

This report explains how the WAM-1 v38 pusher plane was turned into a
tail-sitting, thrust-vectored VTOL **in Gazebo**, what physics and control are
inside, what the simulation showed, and what it does **not** prove.

## 1. Concept: WAM-1 VTOL-CR (v2, tail-sitter)

| Item | Choice |
|---|---|
| Airframe | WAM-1 **v38** (pusher motor in the tail, X-tail with 4 fins, high wing, 0.994 m span) |
| Layout | **Tail-sitter**: the plane stands vertically on four pegs on the X-tail tips, takes off and lands on its tail |
| VTOL system | **One coaxial counter-rotating pair** (upper CCW orange, lower CW grey) on a **2-axis gimbal at the tail cone** (pivot x = −0.480 m, disc planes x = −0.505 and −0.535 m) |
| Why coaxial | No tail rotor or extra booms; yaw is controlled by thrust difference between the two rotors; rotor drag torque cancels at equal thrust |
| Why thrust vectored | The rotor pair sits 0.52 m behind the CG, so a small gimbal angle gives a large pitch/roll/reserve moment; it lets the controller hold attitude in hover and brake in the pitch-up |
| Cruise | Wing-borne: the wing carries the weight, the rear coaxial pair pushes (about 1.6 N), the X-tail flaps and flaperons control it |
| Moving parts | Real hinge geometry from the v38 STLs: 4 X-tail flaps, 2 wing flaperons, gimbal yaw, gimbal tilt, 2 rotors |
| Naming | "VTOL-CR" = coaxial rotor. This is a simulation concept, not a WAM-1 version |

Why a tail-sitter with a rear coaxial pair: no extra booms, no tilt-wings, the
v38 airframe shape stays intact, and the propeller that is already at the tail
becomes the lift unit. The price is a hover attitude with the nose straight up
(gimbal lock in Euler angles), a pitch-over transition and a landing on the
X-tail.

## 2. From v38 CAD to Gazebo

`tools/build_meshes.py` reads the v38 STL exports in `assembly_v36/` (our private CAD repo) and
`parts/Flaperon*.stl`, and writes 14 STL meshes in
`gazebo/models/wam1_vtol/meshes/` (about 4.8 MB total, decimated with quadric
decimation to 24–28k faces per big part):

| Mesh | Source parts | Faces out |
|---|---|---|
| `fuselage.stl` | `WAM1_Fuselage_Front_Skin_v4`, `WAM1_Fus2_trim_v2`, `_all/Fus3..Fus5_trimmed`, `WAM1_Nose_Tip_v2` | 28 000 |
| `wing.stl` | `WAM1_Wing_C_alignedB_v1`, `WAM1_Wing1L_alignedB_v1`, `WAM1_Wing1R_mirrorOfL_v1`, `_all/Wing2..3` | 24 000 |
| `tail.stl` | `_all/Tail_Hub*`, four v34 fins, pusher prop from the v38 export | 32 000 |
| `flap_ur.stl`, `flap_ul.stl`, `flap_ll.stl`, `flap_lr.stl` | the movable flap part of each fin, in its hinge frame (origin = hinge, +X = hinge axis) | 2 200 each |
| `aileron_l.stl`, `aileron_r.stl` | wing flaperons (3 printed parts per side), in the hinge frame | 2 200 each |
| `gimbal_base.stl`, `gimbal_yaw.stl`, `gimbal_tilt.stl`, `rotor.stl` | new, simulation only: tail gimbal yoke, tilt carrier + motor pod, one rotor mesh used for both rotors | 96 / 12 / 172 / 104 |
| `tail_legs.stl` | new, simulation only: 4 landing pegs on the X-tail tips | 384 |

**Frame conversion** (STL is millimetres in the v38 assembly frame; Gazebo is
ENU in metres with the origin at the CG):

```
X = (y_stl + 465) / 1000      x forward  (nose +0.276 m, tail -0.486 m)
Y = -x_stl / 1000             y left     (wing -0.498 .. +0.498 m)
Z = (z_stl - 25) / 1000       z up
```

**Mass and inertia** (`model.sdf`): 1.55 kg, CG at the model origin,
Ixx = 0.072, Iyy = 0.108, Izz = 0.180 kg·m². 1.29 kg is build C from the
simulation report; 0.26 kg is an **assumed** tail-sit kit mass. The old v38
pusher prop stays in `tail.stl` as a visual; it is not a separate moving part.

**Standing on the tail.** Four peg spheres (r = 12 mm) at body
x = −0.553 m, y = ±0.132 m, z = ±0.120 m define the contact points; the CG
height standing is z_rest = 0.565 m. The world spawn pose is
`0 0 0.575 0 -1.5708 0` (90° pitch, nose up). The ground contact uses simple
boxes (fuselage 0.716 x 0.076 x 0.093 m, wing 0.170 x 0.997 x 0.051 m, tail
0.120 x 0.270 x 0.270 m) plus the 4 peg spheres, not the full STL.

## 3. Moving joints and the rear vector unit

Joint chain: `base_link → j_gimbal_yaw (z) → j_gimbal_tilt (y) →
j_rotor_up / j_rotor_bot (x)`. The thrust axis in the body frame is
`a = Rz(dy)·Ry(−dp)·x`; the controller sets `dp = asin(az)` and
`dy = atan2(ay, ax)` from the force demand.

| Joint | Range | Command |
|---|---|---|
| `j_flap_ur` | ±0.92 rad | `de − dr` |
| `j_flap_ul` | ±0.92 rad | `de + dr` |
| `j_flap_ll` | ±0.92 rad | `−de + dr` |
| `j_flap_lr` | ±0.92 rad | `−de − dr` |
| `j_aileron_l` | ±0.35 rad | `+da` |
| `j_aileron_r` | ±0.35 rad | `−da` |
| `j_gimbal_yaw` | ±0.42 rad | `dy` (command limit ±0.38 rad) |
| `j_gimbal_tilt` | ±0.42 rad | `dp` (command limit ±0.38 rad) |
| `j_rotor_up`, `j_rotor_bot` | continuous | spin visual only |

`de`, `dr` saturate at ±0.45 rad (±25.8°), `da` at ±0.35 rad (±20°). The hinge
offset is real geometry from the STLs: e.g. flap UR hinge at
(−0.445, −0.0658, 0.0534) m with axis (0, −0.7071, 0.7071), aileron L hinge at
(−0.071, 0.231, 0.0254) m with axis (0, −0.9992, −0.0399). The hinge limits
were raised from ±0.45 to ±0.92 rad so a flap can reach `de + dr` = ±0.90 rad
without clipping.

The drag/lift force of the deflected surfaces is not a contact force in
Gazebo: like the rest of the aero model it is computed in Python from the
same joint angles and added to the base_link wrench.

## 4. Flight model (computed in Python, applied as a wrench)

Gazebo handles rigid-body dynamics, gravity, ground contact and the joints.
Everything aerodynamic or propulsive is in `tools/wam1_vtol.py` and applied to
`base_link` with `ApplyLinkWrench`. This is the same model as the stand-alone
RK4 check, so the two runners can be compared directly.

### Wing

| Parameter | Value | Parameter | Value |
|---|---|---|---|
| S | 0.1346 m² | CL0 | 0.32 |
| b | 0.994 m | CLa | 5.44 /rad |
| MAC | 0.1451 m | CD0 | 0.040 |
| CLmax | 1.25 at alpha 0.24 rad | k (induced) | 0.049 |
| CY_beta | −0.55 | Cl_beta | −0.068 |
| Clp | −0.45 | Cmq | −10.0 |
| Cnr | −0.12 | Cl_delta_a | 0.10 /rad |

Lift acts perpendicular to the airflow in the body x-z plane, drag opposite to
velocity, with a smooth stall roll-off above alpha = 0.14 rad and a flat-plate
drag rise past stall. Values come from our WAM-1 simulation report (build C, private CAD repo).

### X-tail and flaperons

Four fins = 0.0564 m² total, split into an effective horizontal (0.0282 m²,
CLa 3.2, 50 % wing downwash) and vertical (0.0282 m², CLa 2.6) tail at
x = −0.430 m. Each flap moves on its own hinge axis; the mix is
`UR = de − dr`, `UL = de + dr`, `LL = −de + dr`, `LR = −de − dr`.
The two wing flaperons (S_a = 0.0151 m² each, at x = −0.092 m, y = ±0.231 m,
CLa_a 2.2) move as `l = +da`, `r = −da`. `de` and `dr` are limited to
±0.45 rad, `da` to ±0.35 rad.

### Rear coaxial pair

| Item | Value |
|---|---|
| Pivot | tail cone, x = −0.480 m from CG; upper disc x = −0.505 m, lower disc x = −0.535 m; thrust centre x_m = −0.520 m |
| Thrust axis | `a = Rz(dy)·Ry(−dp)·x`; gimbal limit ±0.38 rad (±22°) each |
| Max thrust | 14 N per rotor, 28 N total; total applied limited to 93 % (26 N) |
| Yaw | `M_z = kQ (T_top − T_bot)`, kQ = 0.03 m |
| Advance ratio | thrust falls linearly to zero at v_h = 26 m/s |
| Moment | the pair sits 0.52 m behind the CG, so the controller feeds the `r × F` term forward; the gimbal turns this into pitch/roll moments |
| Push in cruise | the same rear pair, about 1.6 N, along body x |

## 5. Controller

`Controller.step()` runs from the state (position, velocity, attitude, body
rates), returns `dp`, `dy`, the two rotor thrusts and the three surface
commands `de`, `dr`, `da`. It is shared by `sim_local.py` and `gz_run.py`.

**Phase machine:**
`IDLE → TAKEOFF → HOLD → TRANSITION → CRUISE → TRANSITION_BACK → HOVER_RETURN → DESCENT → LANDED → DONE`

- **Take-off / hold** (tail-sit hover): a position-velocity loop makes a force
  demand `F = m (a + g e_z)`; the desired body x axis (the rotor axis) points
  along `F`, with the heading held by `R_from_axis_heading`. A geometric
  attitude loop (`M = I (kp e_R + kd (ω_des − ω))`) tracks it. The gimbal
  inserts `M_gim` by small thrust offsets `az = M_y / (|x_m| T)`,
  `ay = −M_z / (|x_m| T)` and yaw by differential thrust.
- **Transition** (pitch-over): below 8 m/s the same force-vector control
  accelerates along x; above 8 m/s the wing takes the load and the aircraft
  flies wing-borne, the rear pair pushing.
- **Cruise**: bank-to-turn from the heading error to the active waypoint
  (bank limit ≈ 31°), pitch trim for level lift at the current airspeed plus
  altitude and climb-rate feedback, yaw held along the flight path.
  Allocator: `chi = clamp((q_dyn − 25)/45, 0, 1)` splits the moment between
  the flaps/flaperons (full authority when `chi = 1`) and the gimbal. Flaps
  and flaperons move on their real hinges with the mix above.
- **Pitch-up / transition back** (TRANSITION_BACK): when `d_pad < 55 m`, the
  guidance aims at the pad and limits roll to ±0.22 rad; the phase starts when
  the closing speed > 0.6 m/s, |roll| < 0.30 rad, heading error to the pad
  < 0.15 rad and `d_pad > 12 m`. Flare law: `kv = 0.10 → 0.40` over 5 s,
  `a_max = 2 → 5`, `kp_back = 0.30`, `vz_cmd` limited to −0.8 … +1.5 m/s,
  `a_z = 1.5 (vz_cmd − vz)`; the thrust axis slew is limited to 0.50 rad/s;
  attitude gains `kp_att_back = 14`, `kd_att_back = 10`. The thrust axis turns
  from body x (forward, wing-borne) to body −z (tail-sit thrust).
- **Hover return / descent**: tail-sit position loop over the pad, then
  vertical descent at up to 2.0 m/s, rate limited; touchdown when z reaches
  z_rest + 0.012 m, then motors off.

**Waypoints** (m, z up): (75, 0, 22), (120, 0, 22), (160, 40, 22), (125, 85, 22),
(45, 85, 22), (30, 60, 22), (0, 8, 21); pad at (0, 0, 21). The last leg points
straight at the pad.

## 6. Gazebo integration

- **World** `gazebo/worlds/wam1_coast.sdf`: 250 Hz physics (4 ms step), sand
  land for y < 38 m, sea band for y > 38 m, take-off pad at (0, 0), marker
  posts, two boats, sun and fill lights. Plugins: Physics, UserCommands,
  SceneBroadcaster, Sensors (OGRE2, headless), ApplyLinkWrench.
- **Runner** `tools/gz_run.py`: starts `gz sim -v 3 -s -r`, listens to
  `/world/wam1_coast/dynamic_pose/info` (50 Hz), computes velocity and body
  rates from pose differences, calls `Controller.step(dt)` every pose, sends
  the joint targets to `/model/wam1_vtol/joint/<joint>/cmd_pos` and the change
  of the total wrench to `/world/wam1_coast/wrench/persistent` on
  `wam1_vtol::base_link` (the persistent wrench is additive, so the runner
  sends `W_new − W_sent`). At the end it zeroes the wrench. CSV is logged at
  20 Hz. `du_deg` and `dl_deg` in the CSV are hinge angles read back from the
  Gazebo link poses, so they show what the joint really did.
- **Cameras**: `chase_camera` (rear quarter, 800x450, 10 Hz) for
  TRANSITION / CRUISE / TRANSITION_BACK, `hover_camera` (side, 800x450, 10 Hz)
  for the tail-sit phases. Frames are saved as JPEG with a `frames.csv` that
  says which camera took each frame; `make_video.py` overlays telemetry.
- **Environment**: Gazebo Sim 10.7.0 (Jetty) from conda-forge through pixi
  (`gazebo/pixi.toml`), Windows, no GUI. The full run took 137.8 s of wall
  time for 68.2 s of flight.

## 7. Results

### 7.1 Gazebo run (`media/gz_run.csv`, 19 Dec 2026)

| Phase | Start (s) | Duration (s) | Notes |
|---|---|---|---|
| IDLE | 0.0 | 1.0 | on the pegs, z = 0.565 m |
| TAKEOFF | 1.0 | 10.3 | z 0.57 → 19.7 m, max climb 2.00 m/s, peak thrust 22.6 N (T/W 1.49) |
| HOLD | 11.4 | 1.5 | 19.7 – 20.0 m, thrust 14.5 N |
| TRANSITION | 12.9 | 9.0 | body tilt 0° → 78°, speed to 16.2 m/s, z 19.6 – 25.8 m |
| CRUISE | 21.9 | 21.2 | mean V 16.76 m/s (15.83 – 17.28), alt 20.1 – 26.6 m, max roll 31.5°, mean pitch 6.1°, mean thrust 1.56 N, max de 3.5°, da −10.7 … +7.9° |
| TRANSITION_BACK | 43.1 | 7.4 | V 17.5 → 3.0 m/s, z 21.1 → 30.4 m, peak thrust 15.0 N, de/dr reach ±25.8°, LR hinge ±51.6° |
| HOVER_RETURN | 50.5 | 1.0 | tail-sit over the pad, 27.4 – 28.5 m |
| DESCENT | 51.6 | 14.6 | vertical at up to 2.0 m/s, z 27.4 → 0.60 m |
| LANDED / DONE | 66.2 | 4.0 | touchdown at (−0.02, −0.05) m, **0.05 m from pad centre**, z = 0.565 m |

Max logged airspeed 17.49 m/s, gimbal pitch max |13.4°|, gimbal yaw max
|7.1°|, 705 camera frames (378 chase, 327 hover), 70.5 s of video.

**The ±51.6° flap spike at t ≈ 46 s.** In the flight profile the LR hinge
(orange) spikes to ±51.6° at 45.8 – 46.7 s and flips sign between steps. From
the CSV: `de = dr = ±25.78°` (the ±0.45 rad command limit), so
`LR = −de − dr = ∓51.57° = ∓0.90 rad`; the joint limit is ±0.92 rad, so the
joint itself does not clip. `da` never passes 10.7°. The sign flip is
controller chattering with the surfaces saturated — see the rough edge.

### 7.2 Stand-alone 6-DOF check (`media/local_run.csv`)

RK4 at 400 Hz, controller at 100 Hz, no Gazebo, same model and controller:

```
local 6-DOF run: 1363 rows, t_done=68.15, wall 16.8 s
max speed 17.50 m/s, min z 0.565 m, final phase DONE
phase timeline: IDLE@0.0s -> TAKEOFF@1.0s -> HOLD@11.4s -> TRANSITION@12.9s -> CRUISE@21.9s
          -> TRANSITION_BACK@43.0s -> HOVER_RETURN@50.5s -> DESCENT@51.6s -> LANDED@66.2s
cruise: mean V 16.76 m/s, alt 20.1..26.6 m, max |roll| 31.7 deg, mean |pitch| 6.2 deg,
        mean T 1.59 N, max |de| 3.5 deg, max |da| 10.2 deg
final: x -0.03 y -0.05 z 0.565 m, xy distance to pad 0.06 m
RESULT: PASS
```

The two runs agree closely: same phases, same duration within 0.02 s, same
cruise mean speed to 0.01 m/s, same landing point within 1 cm.

### 7.3 Joint probe in Gazebo

A separate probe (`probe_joints.py`, temp folder, not in the repo) published
a step target on each joint topic and read the link poses back:

| Joint | Command (rad) | Measured (rad) |
|---|---|---|
| `j_flap_ur`, `j_flap_ul`, `j_flap_ll`, `j_flap_lr` | +0.30 | +0.305 |
| `j_aileron_l` / `j_aileron_r` | ±0.25 | +0.254 / −0.254 |
| `j_gimbal_yaw` | +0.20 | +0.203 |
| `j_gimbal_tilt` | +0.15 | +0.152 |
| `j_rotor_up`, `j_rotor_bot` | velocity command | ±2.12 rad after the test |

The model stayed at z = 0.565 m on its pegs, and the links with a moving
joint reported a non-zero motion ("moved 0.0" for the fixed ones).

### 7.4 Robustness sweep (stand-alone 6-DOF)

A 9-variant sweep of the TRANSITION_BACK parameters (flare speed, ramp time,
tilt rate, attitude gains, back-transition distance) in the local runner:
all 9 variants reach LANDED and DONE. The script is a temp file, not in the
repo.

### 7.5 Unit tests

`python -m unittest discover -s vtol_sim/tests -v`: **14 tests OK**.

## 8. Problems found and fixed while building this

1. **Angle of attack sign.** The first model used `atan2(w, u)`; with z up and
   a nose-up aircraft, `w` is negative, so lift had the wrong sign. Fixed to
   `atan2(−w, u)`.
2. **Rotor moment and zero-deflection aero moment.** The allocator cancels
   the zero-deflection aero moment before adding `M_des`, and the gimbal
   takes the rest of the moment demand as small thrust-vector offsets.
3. **Tilting a quad by gimbal alone is not possible.** The body must tilt
   toward the force like a quadcopter; the gimbal is only for attitude trims.
4. **Wing downforce during the pitch-over.** Hand-over to wing-borne
   guidance above 8 m/s lets the wing carry the load while the rear pair
   pushes.
5. **Slow controller clock in the first Gazebo run.** The runner called the
   controller once per 20 ms pose message but told it 10 ms had passed.
   Fixed: `c.step(dts)` uses the real time between poses.
6. **Rotors drawn at the CG instead of the tail (v1 bug).** SDFormat link
   poses are relative to the **model frame**, not the parent link. The gimbal
   tilt and both rotor links had poses written as offsets from the parent, so
   the rotors sat near the CG. Fixed: `gimbal_tilt` pose −0.480,
   `rotor_up` −0.505, `rotor_bot` −0.535. The joint probe now reports motion
   only for the commanded joints ("moved 0.0" for the rest), and the rotors
   are at the tail in the photos.
7. **Flap joint limit too small.** With ±0.45 rad in the SDF, a flap hit the
   joint limit at 25.8° even though the command mix (`de + dr`) can reach
   ±0.90 rad. Raised to ±0.92 rad; the LR hinge now reaches ±51.57°.
8. **Unstable pitch-up.** The first back-transition (fast tilt, wing-borne
   attitude gains) diverged. The phase was redesigned: align to the pad within
   55 m with roll limited to ±0.22 rad, flare law `kv 0.10 → 0.40` over 5 s,
   `a_max 2 → 5`, altitude rate loop `a_z = 1.5 (vz_cmd − vz)`, thrust-axis
   slew 0.50 rad/s, separate attitude gains `kp 14 / kd 10`. All 9 sweep
   variants now land, and the Gazebo run lands 0.05 m from the pad.
9. **Still rough: flap chatter in the pitch-up.** At t ≈ 46 s `de` and `dr`
   sit at ±25.78° and the solved sign flips from step to step; the LR hinge
   flips between +51.57° and −51.57°. The 20 Hz log records it, the aircraft
   recovers and lands, but the maneuver is not smooth. Not fixed.

## 9. Limits and risks

- **Not hardware ready.** No kit is built, weighed or flown. The 0.26 kg kit
  mass and the 14 N per rotor are assumptions. With two 10x4.7 props on small
  motors this is plausible, but a real gimbal and pack could be heavier.
- **Thrust is not Gazebo motor physics.** The force is applied on `base_link`
  by the Python script; the rotor links spin visually, slower than real.
- **Simple aero.** No CFD/VSPAERO, no prop slipstream, no ground effect, no
  rotor–wing or rotor–tail interference, no wind or turbulence, no
  compressibility, no structural flexibility. Transition and hover numbers
  are only as good as these assumptions.
- **Aero surfaces are linear.** Control surfaces saturate at ±25.8° (`de`,
  `dr`) and ±20° (`da`); stall is a smooth curve, not a full stall model.
- **Gazebo contact** uses simple boxes and 4 peg spheres, not the full STL;
  the landing is vertical and gentle, so this is acceptable for a vertical
  take-off and landing case.
- **Controller is PC-side Python.** No timing guarantees, no sensor model, no
  failure cases.
- **Euler angles near the tail-sit.** Near 90° pitch (nose up) the Euler
  roll/pitch pair is degenerate in the logs and the plots; use body tilt
  (`tilt_deg`) for the tail-sit attitude.
- **Pitch-up is the weak point.** Angle of attack above 60° for about 2 s,
  about 9 m of climb while slowing, flaps at their command limit with sign
  chatter.
- **AI is not part of the flight.** The detector in `ai/` was run on still
  photos, not on the Gazebo frames or on live video.

## 10. Next steps

1. Weigh the real kit and update `Params` and `model.sdf`.
2. Compare the wing/tail model with VSPAERO results for v38.
3. Tune the pitch-up: add a command rate limit or a hysteresis on the surface
   allocator to stop the flap chatter, and cap the angle of attack and climb.
4. Add wind, ground effect and prop slipstream to the Gazebo world.
5. Run the AI detector on chase-camera frames / flight video.
6. Use the result to decide whether a physical WAM-1 tail-sitting coaxial
   VTOL kit is worth printing and testing.
