# Mission profiles

All figures come from `analysis/sizing.py` and `analysis/survey_planner.py` (baseline 4 kg configuration unless stated). They are model outputs, not flight results.

| Mission | Altitude | Payload | Profile | Key numbers |
|---|---|---|---|---|
| Rapid response to an alert | 100 m | RGB gimbal | VTOL launch, 20 m/s dash, loiter | 20 km dash is about 18 min from alarm to eyes on target; 40 km about 35 min |
| Coastline patrol | 120 m | RGB | Follow shoreline at 16 m/s | 100 km of coast is about 1.7 h of flying |
| Mangrove mapping | 100 m | RGB plus multispectral | Lawnmower, 70% side overlap | 2.7 cm/px ground sample distance, about 2.6 km²/h |
| Marine survey / oil sheen | 60 to 120 m | RGB with polariser | Slow passes, steady camera | 1.6 cm/px at 60 m; 8 m/s limit for half-pixel blur at 1/1000 s |
| Detection analytics | any | any | Edge AI on live feed | alerts only; raw data stays on board |

## What this means
- The aircraft is a **response and reach** tool. It does not replace stations or satellites for continuous areal coverage: re-mapping 176 km² at about 3 km²/h takes tens of flight hours.
- Battery-only radius is about 47 km with a 30% reserve, against about 5 km for a 25 min multirotor.
- Slower flight for a steadier look is real physics: image blur limits speed at low altitude, which is why altitude and speed are mission parameters.
