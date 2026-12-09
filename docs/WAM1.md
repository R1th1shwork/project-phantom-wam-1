# WAM-1 (White Angel Mark-1)

First Project Phantom airframe designed by the team. A **conventional fixed-wing proof of concept**, not a VTOL.

## Why build it first
- Validates the pusher X-tail layout.
- Validates a 3D-printed, locally repairable structure.
- Gives the team a real build, test and fly loop before VTOL hardware adds cost and risk.

## Configuration (v1)
| Item | Choice |
|---|---|
| Layout | Pusher, X-tail (4 surfaces) |
| Base | Eclipson Model A (third-party design; files not redistributed here), modified |
| Material | PLA, printed on a Creality K2 Plus (0.16 mm, 2 walls, 5% infill) |
| Motor and prop | A2212 1000KV, 10x4.5 |
| Battery | 4S 2500 mAh |
| Radio | RadioLink R12F |
| Video | Analog FPV |
| Not in v1 | landing gear, flaps, carbon rods |
| Pilot | Hired pilot |

## Printed design files (in `cad/`)
- `cad/v34_final_fins/`: final flat-root X-tail fins v34 (four fin bodies, four print-in-place flaps, K2 Plus textured-PEI 3MF for the UR fin). Digitally fit-checked: no overlaps, 0.15 mm hub-blade gaps. One fin has been printed; two other fin prints failed and we are working on it.
- `cad/tail_hub/`: tail hub the fins lock into (our own design).
- `docs/BUILD_INDEX.md`: full version history, geometry and print settings. `docs/flap_motion_proof.png`: flap motion check.

## Print approach
Short print jobs starting from the rear: rear fuselage, then four X-tail fins. Fin flaps print in place. Fins attach to the tail hub from the side. Each fin takes a standing servo with an external pushrod to a separate control horn (easier to repair). Flap is about 30% of chord.

## Known issue
As designed, the centre of gravity sits too far aft, so it will not be flown in this state. Our 29 Nov analysis (`flight_analysis/`) suggests the wing and motor are big enough, so CG is the blocker. Planned fix: move the wing aft and/or lighten the tail, then confirm with real measured weights using `analysis/cg_calc.py`. Wing and saddle redesign follows the rear fuselage.

## Status
- [x] Layout and component choices fixed
- [x] Tail hub printed
- [x] One fin printed (two other prints failed, retrying)
- [ ] Rear fuselage and all four fins printed and assembled
- [ ] CG and wing position corrected
- [ ] Ground tests (motor, servo throws, range)
- [ ] First flight

See `docs/ARCHITECTURE.md` for the longer-term idea. None of it is built.
