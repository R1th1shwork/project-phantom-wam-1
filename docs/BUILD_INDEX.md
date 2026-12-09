# WAM-1 (White Angel Mark-1) — project index and restore guide
Project Phantom (Phantm), UAE. Written 2026-12-02 for the move to a new laptop.
Everything below describes the folder `WAM-1` (originally `C:\Users\rithi\OneDrive\Desktop\WAM-1`).

## What WAM-1 is
3D-printed PLA analog-FPV pusher airframe based on the Eclipson Model A, with an X-tail of four fins
(UR, UL, LL, LR). Each fin has an SG90 servo, a print-in-place flap, and a lock key into the tail hub.
Printed on a Creality K2 Plus, textured PEI plate, PLA, one fin + key per plate.
`WAM1_Tail_Hub_smooth.stl` is Rithish's own design and must not change; fins are made to fit it.

## Folder map
| Folder / file | What it is |
|---|---|
| `White_Angel-1*.FCStd` | Base airframe FreeCAD models (before_surface_removal, before_wire_bore, current) |
| `parts/` (Canopy, Fus1-5, Wing*, HTP, VTP, Elev*, Flaperon*, Spinner*, Motor_holder ...) | Original Eclipson Model A part STLs (base model parts) |
| `parts/WAM1_*_print.stl`, `WAM1_Motor_Pod_print.stl` | First WAM-1 print parts (pod, hub, fins) |
| `parts/print/` | Every fin/hub/flap/key version v2 to v29 + print plates (.3mf) + `WAM1_build_ext25_v30.py` |
| `parts/assembly/` | Early assembly STLs (ASM_*, MOCK_*) |
| `assembly_v11`, `assembly_v28`, `assembly_v29` | Full tail assembly in world frame (fins, flaps, keys, hub) for those versions |
| `WAM1_Fin_v14..v26_*.FCStd`, `WAM1_Fin_Servo_Mockup`, `WAM1_One_Fin_ExternalRod`, `WAM1_Tail_Assembly*.FCStd` | FreeCAD working models of the fin / tail assembly versions (.FCBak = automatic backups) |
| `creality_v29` | v29 print files: in-place fin+flap STLs (all 4), hinge test, 4-plate 3MF, UR 3MF (+ slots-clear v2) |
| `creality_v31` | Two-piece (body + saddle foot) experiment. Abandoned by user. |
| `creality_v32` | One-piece fin with integrated saddle (v29 + gable roof over pocket). 3MF for UR. |
| `creality_v33` | Flat-root fin, no saddle. STLs for all 4 + UR 3MF. Superseded by v34. |
| `creality_v34` | **Latest. FINAL flat-root fin**, key-channel roof raised 0.2 mm. STLs for all 4 + UR 3MF. |
| `fit_view_v31`, `fit_view_v33` | World-frame fit-check STLs (hub, fins, flaps, keys) for FreeCAD review; `WAM1_v31_fit.FCStd` |
| `flight_analysis/` | Flight calc scripts and `WAM1_flight_analysis_2026-11-29.md` |
| `RD_Industries_Stand/` | Desk stand with the RD INDUSTRIES logo. Latest = `RD_Industries_Desk_Stand_v5.stl` / `..._Tall_K2Plus.3mf` |
| `pipeline/` | Build and check scripts + the data they need (see below) |

## Fin version history (short)
- v2 smooth/strong, v3 hub-fit, v4 servo saddle + hatch cover, v5 lock key, v6 horn key, v7 window horn,
  v8 nose servo, v9 real servo, v10 servo ears, v11 no-servo (+ lock keys v11, `assembly_v11`).
- v12/v13 external rod, v14 small flap, v15 long flap, v16-v26 smoothing / no horn / SG90 / 2 ears / clean / servo raised.
- v27-v29 `FinFixed` + print-in-place flap. **v29 = the flap and hinge that print perfectly** (do not change).
- v30 hinge test piece. v31 two-piece (abandoned). v32 one-piece + saddle (needs thin saddle support).
- v33 flat root, no saddle. **v34 = v33 + 0.2 mm higher key-channel roof (current final).**

## Key geometry (so the work can be rebuilt)
- Canonical fin frame: x thickness, y chord (TE -950, LE -829.87), z radial. Fin z 11.09-190, 21.6 wide, 120.13 long.
- World = R^T * canon + (0,0,12.66), a = -radians(90 - PHI), R = [[c,0,s],[0,1,0],[-s,0,c]];
  PHI: UR 45, UL 135, LL 225, LR 315. Hub files are in the hub's own frame (Wd = (x, z-937, -y)).
- Hub pocket (canonical UR): blades x 2.4-3.4 and 4.2-5.0 each side, y -869.4..-848.6, z up to ~44, cap block z 40-44;
  fin pocket x +-2.4, y -869.8..-848.2, z 21-40.3; key channel x +-2.2, y -848.6..-826, z 23.2-39.4 (v34: roof to 39.6);
  wire hole 5.2 x 9.6.
- v33/v34 fin = v29 fin minus a 45 deg gable prism over the pocket (x +-3.55, apex z 48.15), cut flat at z = 21, shifted -21 for printing.
- Fit results (digital only, all 4 fins, v34): zero overlap fin/flap/key vs hub; hub-blade gaps 0.15 mm/side;
  key-to-fin 0.20 mm min, key-to-hub 0.40 mm; flap sweep +-30 deg clear. Free play about +-0.14 mm and +-0.5 deg.
- NOT yet printed or tested: any v31-v34 fin; root test piece (bottom 25 mm) was proposed as a check.
- Known risks: 0.5 mm fin walls between hub blades; 0.15 mm gaps tight for PLA; flat root floats 4.4-11.7 mm above round hub body
  (fin held only by blades + key; v32 saddle version seats on the hub instead).

## Print settings used (Creality Print 7.3.2, printer "Creality K2 0.4 nozzle")
0.16 mm Standard, Generic PLA, Textured PEI, wall loops 2, infill 5%, seam back, brim outer-only 3 mm,
support on (normal auto, threshold 30, build-plate-only), support blockers over hub pocket/key channel/wire hole,
bridge flow 0.9, bridge speed 10. Key printed rotated [0,-90,0] beside the fin. UR v34: ~3 h 34 min, 53.9 g.
RD stand: 0.20 mm Standard, wall loops 3, infill 10%, no support needed (~1 h 10 min, 36 g).
Red volumes in Creality Print are support blockers (no-print zones), not material.

## Pipeline folder (needs Python 3 with numpy, trimesh, manifold3d, scipy, shapely, matplotlib)
- Data: `fixed_{UR,UL,LL,LR}_ext24_man.npz` (fin solid), `flap_{K}_ext24.stl`, `hub_canon_UR.stl`.
- `build_ext24.py` original fin builder; `build_v31.py` .. `build_v34.py` the versions above (run as `python build_v34.py UR`).
- `fitcheck34.py`, `world33.py`, `play34.py`, `sec33.py`, `sag33.py`, `sweep31.py`, `hubm.py` fit / play / section / overhang checks.
- `rd_stand_build5.py` builds the RD INDUSTRIES stand (needs the logo image).
- Scripts use paths under /tmp and /mnt/user-data/uploads/WAM-1/parts/print/ — edit those paths for the new laptop.

## Parked / open
- Wing and CG redesign (parked). UL / LL / LR print projects for v34 not yet created (STLs exist).
- Build projects for UL, LL, LR need the same blockers: box [24,48,30] at [0,41.935,-70.5] and [8,14,40] at [0,11.935,-64.5] on the fin object.
