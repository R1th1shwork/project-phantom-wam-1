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
| Material | PLA, printed on a Creality K2 Plus |
| Motor and prop | A2212 1000KV, 10x4.5 |
| Battery | 4S 2500 mAh |
| Radio | RadioLink R12F |
| Video | Analog FPV |
| Not in v1 | landing gear, flaps, carbon rods |
| Pilot | Hired pilot |

## Print approach
Short print jobs starting from the rear: rear fuselage, then four X-tail fins. Fin flaps print in place. Fins attach to the tail hub from the side. Each fin takes a standing servo with an external pushrod to a separate control horn (easier to repair). Flap is about 30% of chord.

## Known issue (design review, 29 Nov)
As designed, the centre of gravity sits about **100 mm too far aft** (static margin about -47% MAC). It will not be flown in this state. Planned fix: move the wing aft by about 100 to 140 mm and/or lighten the tail. Wing and saddle redesign follows the rear fuselage.

## Status
- [x] Layout and component choices fixed
- [ ] Rear fuselage and fins printed and assembled
- [ ] CG and wing position corrected
- [ ] Ground tests (motor, servo throws, range)
- [ ] First flight

## Relation to the full concept
| | WAM-1 | Phantom Sentinel (target) |
|---|---|---|
| Take-off and landing | Hand launch, belly landing (no gear) | VTOL |
| Mass | to be weighed after assembly | about 4 to 4.5 kg (modelled) |
| Solar | none | wing cells |
| Payload bay | none | swappable |
| Edge AI | none | on board |
