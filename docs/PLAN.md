# Plan (Check-in 2)

Goal: by the 19 Dec final submission, have a basic WAM-1 prototype built and as close to flying as possible, plus an honest roadmap to a solar VTOL for Al Dhafra rangers.

## Principle
Prove each risky idea on the cheapest thing that can test it. Claim only what has evidence.

## Milestones

| Date (UAE) | Deliverable | Evidence |
|---|---|---|
| 10 Dec | Check-in 2: this repo, build log, CG calculator, plan | `analysis/cg_calc.py`, tests, `LOGBOOK.md` |
| 11-14 Dec | Fix the failed fin prints; print and assemble rear fuselage and X-tail; weigh every part; CG fix designed (wing moved aft) | photos, FreeCAD files, CG sheet |
| 15 Dec | Milestone 3 (pass or fail): WAM-1 hardware status, ground tests (motor, servo throw, range check), updated log | video, test log |
| 16-18 Dec | Edge-AI proof on recorded coastal and mangrove footage: detect, geotag, emit alert packet, all offline | notebook, sample alert JSON |
| 19 Dec | Final submission: report, demo video, honest status table | this repo |
| 27 Dec | Demo day (Track 1), if selected | live explanation, WAM-1 on table |

## Workstreams

1. **Airframe.** Finish WAM-1 (pusher, X-tail, A2212 1000KV, 10x4.5 prop, 4S 2500 mAh, PLA). Fix the aft CG before any flight. Flight by a hired pilot only after a ground checklist passes.
2. **Numbers.** Only report what we have measured. Weights and CG come from `analysis/cg_calc.py` with real weigh-ins.
3. **Edge AI.** Run a small detector on a Jetson-class board against recorded footage; measure latency and power. Send only alerts (class, position, time, thumbnail).
4. **Roadmap.** VTOL and solar are future ideas only; nothing promised.

## Definition of done for the final
- Every number in the report comes from something we measured, and we say how.
- Status table shows built, tested and planned separately.
- At least one measured result from our own hardware (ground test, flight or edge-AI benchmark).
