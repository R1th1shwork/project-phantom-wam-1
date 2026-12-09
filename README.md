# Project Phantom WAM-1

**White Angel Mark-1: a 3D-printed, repairable X-tail UAV prototype for Al Dhafra environmental monitoring**
Tatweer Hackathon, Edition 2 · Track 1: Environment · Team Project Phantom
Rithish Dharanidharan (leader) · Atheeq Ahmmed

> Al Dhafra is the hardest place in the UAE to watch and the place that can least afford to lose what it has.
> Satellites revisit on a schedule and dust closes the window. Fixed stations cost too much to put everywhere. A small multirotor gives 20 to 30 minutes.
> The gap between something happening and someone knowing is hours or days.

## Goals

See [GOALS.md](GOALS.md) for the measurable goals and how we will show each one.

## Approach: fly a basic prototype first

We are **not** building the full VTOL for this hackathon. We are building and flying **WAM-1**, a simple, repairable, 3D-printed X-tail pusher, and using it to prove the parts of the idea that matter first:

- a printed airframe that a local technician can reprint and fix,
- a stable, flyable layout (CG verified with real weights, see `analysis/cg_calc.py`),
- analog FPV and a clear camera path for coastal checks,
- an edge-AI alert pipeline demonstrated on recorded footage, with data staying on board.

The full vision (runway-free VTOL, wing solar, swappable payload bay) is the **roadmap**, sized in `analysis/` so the next step is grounded in numbers, not claims.

| Need in Al Dhafra | Prototype (this hackathon) | Roadmap |
|---|---|---|
| No spare runways on islands | Hand launch, belly landing (no gear) | VTOL |
| Long coastlines no station covers | Efficient fixed wing, FPV | Wing solar to stretch battery |
| Different jobs, one aircraft | Camera payload | Swappable payload bay |
| Sensitive reserve and farm data | Edge AI on recorded footage, alerts only | Edge AI on board in flight |
| Repairability | Printed parts, commodity motor/servos/battery | Same |

## What is real today, and what is not

| Item | Status |
|---|---|
| Mission and energy model for the roadmap aircraft (`analysis/`) | **Done, tested** |
| Survey, GSD and response-time model | **Done, tested** |
| CG and static-margin calculator for WAM-1 | **Done, tested**; needs real weights |
| WAM-1 conventional X-tail pusher airframe | **In design and print**, not yet flown ([docs/WAM1.md](docs/WAM1.md)) |
| Earlier test flights on a different high-wing airframe | Done: 4 flights, sensor payload (CO2, pressure, dust) |
| Edge-AI alert pipeline | **Planned** for recorded footage ([docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)) |
| VTOL conversion, wing solar | **Roadmap only**, modelled |

WAM-1 is **not** a VTOL.

## Roadmap sizing: key findings from the models

Run `python analysis/sizing.py`. Full assumptions are in the `Config` dataclass.

1. **A 4 kg VTOL with solar on 60% of a 0.65 m² wing flies about 3.7 h in December** (2.3 h on battery alone). Solar helps by roughly 50%, it does not make the aircraft endless. The cruise load is about 95 W and peak wing output is about 37 W.
2. **Long endurance is a wing-and-weight problem.** A bigger, slower, cleaner configuration (4.5 kg, 1.3 m² wing, L/D 22, 13 m/s) reaches about 12.5 to 14 h in December. That is the target configuration for the full aircraft, not for WAM-1.
3. **We do not beat fixed stations on area rate, and we should not claim to.** At 120 m altitude the mapping rate is about 3 km²/h at 70% side overlap. The mangrove extent of Abu Dhabi is about 176 km², so a full re-map is tens of flight hours. The aircraft wins on **reach and response**: a 20 km dash is about 18 min from alarm to eyes on target, and the battery-only radius is about 47 km, against about 5 km for a 25 min multirotor.
4. **Dust matters.** A hazy day (clearness 0.55) cuts December solar yield by about 30% and endurance to about 3.1 h.

Run `python analysis/plot_results.py` to generate the charts into `assets/`.

## Repository map

```
analysis/sizing.py          energy, solar, hover and endurance model
analysis/survey_planner.py  camera GSD, swath, mapping rate, response time
analysis/plot_results.py    generates charts into assets/
analysis/cg_calc.py         WAM-1 centre of gravity and static margin
tests/test_models.py        hand-calculation and sanity tests
results/*.json              committed outputs of the models
docs/PLAN.md                Check-in 2 plan, milestones to 19 Dec
docs/ARCHITECTURE.md        airframe, payload bay, edge AI, comms, maintenance
docs/MISSIONS.md            Al Dhafra mission profiles with numbers
docs/WAM1.md                prototype status and known issues
docs/RISKS.md               risks and what we will not claim
```

## Reproduce

```bash
pip install -r requirements.txt
python analysis/sizing.py
python analysis/survey_planner.py
python analysis/plot_results.py
pytest -q
```

## Licence and data

Original work in this repository is MIT licensed (see [LICENSE](LICENSE)). WAM-1 starts from the third-party Eclipson Model A design; those files are **not** redistributed here.

## Sources

- Abu Dhabi mangrove extent of about 176 km², mostly on the eastern coast: Environment Agency Abu Dhabi, via [Abu Dhabi Media Office](https://www.mediaoffice.abudhabi/ar/environment/environment-agency-abu-dhabi-launches-mangrove-observatory-to-advance-mangrove-restoration-efforts/).
- Station coverage figure (ten stations, 15 min): from the Tatweer Track 1 challenge brief; we have not independently verified it.
- Solar model: Haurwitz clear-sky irradiance with a dust factor; actuator-disk theory for hover power.
