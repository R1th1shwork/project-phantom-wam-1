# Plan (Check-in 2)

Goal: by the 19 Dec final submission, show a credible, honestly bounded path from the WAM-1 proof of concept to a solar VTOL that gives Al Dhafra rangers early warning.

## Principle
Prove each risky idea on the cheapest thing that can test it. Claim only what has evidence.

## Milestones

| Date (UAE) | Deliverable | Evidence |
|---|---|---|
| 10 Dec | Check-in 2: this repo, mission and energy model, plan | `analysis/`, tests, `results/` |
| 11-14 Dec | WAM-1 rear fuselage and X-tail printed and assembled; CG fix designed (wing moved aft about 100 to 140 mm) | photos, FreeCAD files, CG sheet |
| 15 Dec | Milestone 3 (pass or fail): WAM-1 hardware status, ground tests (motor, servo throw, range check), updated models | video, test log |
| 16-18 Dec | Edge-AI proof on recorded coastal and mangrove footage: detect, geotag, emit alert packet, all offline | notebook, sample alert JSON |
| 19 Dec | Final submission: report, models, demo video, honest status table | this repo |
| 27 Dec | Demo day (Track 1), if selected | live explanation, WAM-1 on table |

## Workstreams

1. **Airframe.** Finish WAM-1 (pusher, X-tail, A2212 1000KV, 10x4.5 prop, 4S 2500 mAh, PLA). Fix the aft CG before any flight. Flight by a hired pilot only after a ground checklist passes.
2. **Energy and mission models.** Keep `analysis/` as the single source of numbers. Every claim in the report must trace to a function and a test.
3. **Edge AI.** Run a small detector on a Jetson-class board against recorded footage; measure latency and power. Send only alerts (class, position, time, thumbnail).
4. **VTOL path.** Design the quad-plane conversion on paper and in the model; no hardware promised before the final.

## Definition of done for the final
- Every number in the report reproducible with one command.
- Status table shows built, modelled and planned separately.
- At least one measured result from our own hardware (ground test, flight or edge-AI benchmark).
