# WAM-1 VTOL-CR — simulation report

*Project Phantom · 19 Dec 2026 · simulation only, nothing built or flown*

This report explains how the WAM-1 v38 pusher plane was turned into a
thrust-vectored VTOL **in Gazebo**, what physics and control are inside, what
the simulation showed, and what it does **not** prove.

## 1. Concept: WAM-1 VTOL-CR

| Item | Choice |
|---|---|
| Airframe | WAM-1 **v38** (pusher motor in the tail, X-tail with 4 fins, high wing, 0.994 m span) |
| VTOL system | **One coaxial counter-rotating pair** (upper CCW orange, lower CW grey) on a 2-axis gimbal, on a low mast above the wing centre |
| Why coaxial | No tail rotor or extra booms; yaw is controlled by thrust difference between the two rotors; rotor drag torque cancels at equal thrust |
| Why thrust vectored | The rotor sits 100 mm above the CG, so tilting it also gives a strong pitch/roll trim moment; it lets the wing keep flying level while the rotor brakes in the back-transition |
| Cruise | Same as v38: wing-borne, pusher only, X-tail and flaperons control it; coaxial rotor at idle with a small forward assist |
| Naming | "VTOL-CR" = coaxial rotor. This is a simulation concept, not a WAM-1 version |

Why a coaxial rotor suits WAM-1: a single rotor on the centreline adds no roll trim
problem, and the second rotor removes the yaw torque that a single rotor would
leave. The price is a heavier, higher mast and rotors that must be sized for
about 1.5 times the aircraft weight.

## 2. From v38 CAD to Gazebo

`tools/build_meshes.py` reads the v38 STL exports in `assembly_v36/` and writes
8 STL meshes in `gazebo/models/wam1_vtol/meshes/` (about 4.8 MB total, decimated
with quadric decimation to 24–28k faces per big part):

| Mesh | Source parts | Faces out |
|---|---|---|
| `fuselage.stl` | `WAM1_Fuselage_Front_Skin_v4`, `WAM1_Fus2_trim_v2`, `_all/Fus3..Fus5_trimmed`, `WAM1_Nose_Tip_v2` | 28 000 |
| `wing.stl` | `WAM1_Wing_C_alignedB_v1`, `WAM1_Wing1L_alignedB_v1`, `WAM1_Wing1R_mirrorOfL_v1`, `_all/Wing2..3` | 24 000 |
| `tail.stl` | `_all/Tail_Hub*`, four v34 fins, pusher prop from the v38 export | see `mesh_report.json` |
| `motor.stl`, `pusher_prop.stl` | pusher motor and 8x6 prop | — |
| `vtol_mast.stl` | new: 60 mm mast + gimbal block + read-head (simulation only) | 130 triangles |
| `rotor_upper.stl`, `rotor_lower.stl` | new: two 10x4.7-style propellers at z = 146 / 122 mm | 72 triangles each |

**Frame conversion** (STL is millimetres in the v38 assembly frame; Gazebo is
ENU in metres with the origin at the CG):

```
X = (y_stl + 465) / 1000      x forward  (nose +0.276 m, tail -0.486 m)
Y = -x_stl / 1000             y left     (wing -0.498 .. +0.498 m)
Z = (z_stl - 25) / 1000       z up
```

**Mass and inertia** (`model.sdf`): 1.55 kg, CG at the model origin,
Ixx = 0.072, Iyy = 0.108, Izz = 0.180 kg·m². 1.29 kg is build C from the
simulation report; 0.26 kg is an **assumed** kit mass. A second, visually
accurate propeller replaces the static v38 prop visual; the mast and rotors are
drawn in blue/orange/grey so the new parts are obvious in the video.

**Collision** shapes are two boxes (fuselage 0.70 x 0.085 x 0.094 m, wing
0.16 x 0.994 x 0.020 m) so the belly rests at z = 0.070 m on the pad.

## 3. Flight model (computed in Python, applied as a wrench)

Gazebo handles rigid-body dynamics, gravity and ground contact. Everything
aerodynamic or propulsive is in `tools/wam1_vtol.py` and applied to `base_link`
with `ApplyLinkWrench`. This is the same model as the stand-alone RK4 check, so
the two runners can be compared directly.

### Wing

| Parameter | Value | Parameter | Value |
|---|---|---|---|
| S | 0.1346 m² | CL0 | 0.32 |
| b | 0.994 m | CLa | 5.44 /rad |
| MAC | 0.1451 m | CD0 | 0.040 |
| CLmax | 1.25 at alpha 0.24 rad | k (induced) | 0.049 |
| CY_beta | -0.55 | Cl_beta | -0.068 |
| Clp | -0.45 | Cmq | -10.0 |
| Cnr | -0.12 | Cl_delta_a | 0.10 /rad |

Lift acts perpendicular to the airflow in the body x-z plane, drag opposite to
velocity, with a smooth stall roll-off above alpha = 0.14 rad and a flat-plate
drag rise past stall. Values come from `WAM1_Simulation_Report/` (build C).

### X-tail and flaperons

Four fins = 0.0564 m² total, split into an effective horizontal (0.0282 m²,
CLa 3.2, 50 % wing downwash) and vertical (0.0282 m², CLa 2.6) tail at
x = -0.395 m. Surfaces are `de` (elevator), `da` (aileron/flaperon) and `dr`
(rudder), each limited to ±0.35 rad (±20°). `de` also moves the X-tail lift,
`da` adds a roll moment, `dr` adds a side force.

### Coaxial rotor and pusher

| Item | Value |
|---|---|
| Rotor position | (0.005, 0, 0.100) m from CG |
| Thrust axis | `a = (cos θ, -sin φ sin θ, cos φ sin θ)`; θ = 0 forward, 90° straight up, up to 120° for braking; φ = ±25° side |
| Max thrust | 14 N per rotor, 28 N total; applied total limited to 93 % (26 N) |
| Yaw | `M_z = kQ (T_top - T_bot)`, kQ = 0.03 m |
| Pusher | 8.86 N static, falls linearly to 0 at 28 m/s, at x = -0.508 m |
| Torque term | The rotor at 100 mm above the CG also makes a moment `r × F`; the controller feeds it forward |

## 4. Controller

`Controller.step()` runs from the state (position, velocity, attitude, body
rates), returns rotor tilt/side angles, the two rotor thrusts, the pusher
command and three surface angles.

**Phase machine:**
`IDLE → TAKEOFF → HOLD → TRANSITION → CRUISE → TRANSITION_BACK → HOVER_RETURN → DESCENT → LANDED → DONE`

- **Take-off / hold** (quad-style): a position-velocity loop makes a force
  demand `F = m (a + g e_z)`; the desired body z axis points along `F`, so the
  whole aircraft tilts toward the force and the rotor stays along body z. A
  geometric attitude loop (`M = I (20 e_R - 7.5 ω)`) tracks it. This is how a
  quadcopter translates, and it is why the rotor above the CG is stable in
  hover with active control.
- **Transition** (below 8 m/s): same quad-style control accelerates along x.
  Above 8 m/s the wing carries the load: wing-borne guidance holds 18 m,
  pitches for level lift and lets the pusher accelerate; the rotor demand
  `R^T F_des − F_aero − F_pusher` covers what the wing does not.
- **Cruise**: bank-to-turn from the heading error to the active waypoint
  (bank limit 35.5°), pitch trim for level lift at the current airspeed plus
  altitude and climb-rate feedback, yaw held along the flight path (beta → 0).
  Pusher speed loop with integral. Rotor: small forward assist
  `0.4 + 0.8 (v_target − V)` N and up to 0.3 mg vertical help; wing-borne trim
  keeps rotor thrust around 1.8 N.
- **Transition back** (wing-borne above 10 m/s): pusher off, the position loop
  toward the pad asks for deceleration, the rotor tilts back (up to 120°) to
  supply backward thrust while altitude is held by wing trim. Below 10 m/s it
  switches to quad-style hover control, holds heading, flies the position loop
  to the pad.
- **Descent**: quad-style vertical descent, rate limit 1.25 m/s, touches down
  at z = 0.070 m, then motors off.

**Allocation:** the aero moment at zero deflection and the rotor's own moment
are cancelled first, then the desired moment is split between the gimbal and
the surfaces by `chi = clamp((q_dyn − 20)/60, 0, 1)` (0 at hover, 1 above
q = 80 Pa). The gimbal provides roll/pitch moments by small thrust-vector
offsets `ΔFx = M_y / z_m`, `ΔFy = −M_x / z_m`, and yaw by differential thrust.
Below about 8 m/s the surfaces have little authority, so the gimbal does the
attitude work.

**Waypoints** (m, z up): (75, 0, 30), (120, 0, 30), (158, 42, 30),
(122, 84, 30), (45, 84, 30), (4, 46, 27), (0, 6, 24); pad at (0, 0).
Back-transition starts when the last waypoint is active and the distance to
the pad is below 120 m.

## 5. Gazebo integration

- **World** `gazebo/worlds/wam1_coast.sdf`: 250 Hz physics (4 ms step), sand
  land for y < 38 m, sea band for y > 38 m, take-off pad at (0, 0), six marker
  posts, two boats, sun and fill lights. Plugins: Physics, UserCommands,
  SceneBroadcaster, Sensors (OGRE2, headless), ApplyLinkWrench.
- **Runner** `tools/gz_run.py`: starts `gz sim -v 3 -s -r`, listens to
  `/world/wam1_coast/dynamic_pose/info` (the model pose is published at 50 Hz),
  computes velocity and body rates from pose differences, calls
  `Controller.step(dt)` every pose, and publishes the change of the total wrench
  to `/world/wam1_coast/wrench/persistent` on `wam1_vtol::base_link` (the
  persistent wrench is additive, so the runner sends `W_new − W_sent`).
  At the end it sends the negative wrench to zero it. CSV is logged at 20 Hz.
- **Camera**: `chase_camera` on the aircraft, 800x450, 10 Hz, OGRE2 headless.
  Frames are saved as JPEG; `make_video.py` overlays telemetry from the CSV.
- **Environment**: Gazebo Sim 10.7.0 (Jetty) from conda-forge through pixi
  (`gazebo/pixi.toml`), Windows, no GUI. The full run took about 18 minutes of
  wall time for 96.7 s of flight; rendering the camera frames is the slow part.

## 6. Results

### 6.1 Gazebo run (`media/gz_run.csv`, 19 Dec 2026)

| Phase | Start (s) | Duration (s) | Notes |
|---|---|---|---|
| IDLE | 0.0 | 1.2 | on pad |
| TAKEOFF | 1.2 | 9.2 | 0.07 → 17.4 m, max climb 2.04 m/s, peak rotor thrust 22.7 N (T/W 1.49), max pitch 6.6° |
| HOLD | 10.5 | 2.0 | 17.5 – 18.0 m, thrust 15.2 N |
| TRANSITION | 12.5 | 8.0 | airspeed to 14.4 m/s at 18 m, rotor tilt 84° → 120° during hand-over |
| CRUISE | 20.5 | 19.4 | mean V 16.47 m/s (14.5 – 17.1), alt 18.0 – 27.5 m, max roll 36.8°, mean pitch 9.3°, mean pusher 1.39 N, mean rotor 1.81 N |
| TRANSITION_BACK | 39.9 | 6.0 | V peaks 20.1 m/s, rotor back to 120° and −25° side, thrust 2.7 – 4.2 N |
| HOVER_RETURN | 45.9 | 27.6 | quad-style return, max V 13.3 m/s, max pitch 25.7°, max roll 9.6°, rotor thrust up to 16.7 N |
| DESCENT | 73.5 | 19.2 | vertical at 1.24 m/s over the pad, min z 0.069 m |
| LANDED / DONE | 92.7 | 2.0 + 2.0 | touchdown at (-0.40, -0.38) m, **0.55 m from pad centre** |

Peak rotor tilt command 120.0° (limit), peak side vector 25.0° (limit), max
logged airspeed 20.05 m/s, max altitude 27.5 m. 967 camera frames,
96.7 s of video.

### 6.2 Stand-alone 6-DOF check (`media/local_run.csv`)

RK4 at 400 Hz, controller at 100 Hz, no Gazebo, same model and controller:

```
local 6-DOF run: 1890 rows, t_done=94.46, wall 34.6 s
max speed 20.06 m/s, min z 0.070 m, final phase DONE
timeline: IDLE@0.0 -> TAKEOFF@1.0 -> HOLD@10.3 -> TRANSITION@12.3 -> CRUISE@20.2
          -> TRANSITION_BACK@39.6 -> HOVER_RETURN@45.6 -> DESCENT@73.4 -> LANDED@92.5
cruise: mean V 16.46 m/s, alt 18.0..27.5 m, max |roll| 36.8 deg, mean |pitch| 9.3 deg,
        mean T pusher 1.40 N, mean T rotor 1.79 N
final: xy (-0.40, -0.38), z 0.070 m
RESULT: PASS
```

The two runs agree closely: same phases, same duration within 0.2 s, same
cruise mean speed to 0.01 m/s, same landing point. The differences are the
small timing offsets at lift-off (ground contact in Gazebo takes a moment to
release) and 0.1–0.3 N in the mean thrusts.

## 7. Problems found and fixed while building this

1. **Angle of attack sign.** The first model used `atan2(w, u)`; with z up and
   a nose-up aircraft, `w` is negative, so lift had the wrong sign and the
   plane dove. Fixed to `atan2(-w, u)`.
2. **Rotor moment and zero-deflection aero moment.** The rotor 100 mm above
   the CG makes a nose-up moment at hover. The allocator now cancels the
   zero-deflection aero moment and the rotor's own moment before adding
   `M_des`, and feeds the rotor moment forward.
3. **Tilting a quad by gimbal alone is not possible.** In an early version the
   aircraft stayed level and slewed the rotor sideways to translate; with the
   thrust applied 100 mm above the CG, the moment needed to hold it level
   cancelled the horizontal thrust and the aircraft was stuck at 6.7 m/s.
   Fixed by making the body tilt toward the force like a quadcopter and using
   the gimbal only for attitude trims.
4. **Wing downforce during transition.** Tilting the nose down to accelerate
   above 10 m/s gave negative angle of attack and the wing pushed down. Fixed
   by handing over to wing-borne guidance above 8 m/s, so the pusher
   accelerates and the rotor only lifts.
5. **Slow controller clock in the first Gazebo run.** The runner called the
   controller once per 20 ms pose message but told it 10 ms had passed, so
   controller time ran at half speed. Fixed: `c.step(dts)` uses the real time
   between poses; the second run is the one reported here (timeline matches
   the local check).
6. **Rough back-transition.** Deceleration is gentle (about 1 m/s²), so the
   aircraft overshoots the pad to roughly (-70, -26) m before hover-return
   brings it back at about 3.5 m/s. It lands correctly, but the maneuver is
   not smooth and should be tuned.

## 8. Limits and risks

- **Not hardware ready.** No kit is built, weighed or flown. The 0.26 kg kit
  mass and the 14 N per rotor are assumptions. With two 10x4.7 props on small
  motors this is plausible, but a real gimbal and pack could be heavier.
- **Simple aero.** No CFD/VSPAERO, no prop slipstream, no ground effect, no
  rotor–wing interference, no wind or turbulence, no compressibility, no
  structural flexibility. Transition and hover-return numbers are only as good
  as these assumptions.
- **Aero surfaces are linear.** Control surfaces saturate at ±20°; stall is a
  smooth curve, not a full stall model.
- **Gazebo contact** uses two simple boxes, not the full STL; the landing is
  vertical and gentle, so this is acceptable for a vertical take-off and
  landing case.
- **Controller is PC-side Python.** No timing guarantees, no sensor model, no
  failure cases.
- **Mission is short.** 19 s of cruise; the waypoint loop is cut by the 120 m
  back-transition trigger after WP5, and the aircraft turns wide at WP4/WP5
  (turn radius at 17 m/s and 35° bank is about 40 m).
- **AI is not part of the flight.** The detector in `ai/` was run on still
  photos, not on the Gazebo frames or on live video.

## 9. Next steps

1. Weigh the real kit and update `Params` and `model.sdf`.
2. Compare the wing/tail model with VSPAERO results for v38.
3. Tune the back-transition: start braking earlier (larger `r_back`), raise the
   deceleration limit and test a longer hover-return with a heading turn toward
   the pad.
4. Add wind, ground effect and prop slipstream to the Gazebo world.
5. Run the AI detector on chase-camera frames / flight video.
6. Use the result to decide whether a physical WAM-1 coaxial VTOL kit is worth
   printing and testing.
