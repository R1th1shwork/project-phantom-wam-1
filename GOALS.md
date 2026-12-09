# Goals

## Mission
Give rangers and maritime staff in Al Dhafra eyes on a coastal or reserve problem within minutes, using an aircraft a local technician can build and repair, with sensitive data staying on the aircraft.

## Hackathon goals (by 19 Dec)

| # | Goal | How we show it | Status |
|---|---|---|---|
| G1 | WAM-1 airframe printed and assembled (pusher, X-tail, A2212 1000KV, 4S 2500 mAh) | photos, print files, weigh-in sheet | In progress |
| G2 | Centre of gravity corrected with measured weights, static margin about +5% to +15% MAC | `analysis/cg_calc.py` output with the real CSV | Not started |
| G3 | Ground tests passed: motor and prop, servo throws, range check, FPV link | video and test log | Not started |
| G4 | First flight attempt by a hired pilot, only if G2 and G3 pass | flight video and log | Not started |
| G5 | Edge-AI alert demo on recorded coastal and mangrove footage, fully offline | notebook, sample alert JSON, latency and power numbers | Not started |
| G6 | Every number in the report reproducible with one command | `pytest` and `analysis/` scripts | Done for the models |

## Stretch goals
- Camera payload mount and a steady-look slow-flight setting.
- Repair test: replace a broken fin or fuselage section from printed spares in under an hour.

## Roadmap (not promised for the hackathon)
Runway-free VTOL, wing solar, swappable payload bay, waterproofing for coastal missions. Sized in `analysis/sizing.py`.

## Non-goals
Claiming VTOL, solar or flight performance that has not been built and measured.
