# Architecture

## 1. Airframe (target)
- Layout: quad-plane. Four lift rotors for vertical flight, one pusher for cruise, X-tail (four surfaces) so no tail structure hangs below the boom on landing.
- Structure: 3D-printed PLA/PETG shells with a conventional spar; sections sized to print on a large-format bed and swap individually.
- Wing: cells on the upper surface (about 60 to 70% coverage). Cells are an energy supplement, not the primary supply: see `analysis/sizing.py`.
- Marine hardening: sealed fuselage, conformal-coated electronics, corrosion-resistant fasteners, rinse after every coastal flight.

## 2. Payload bay (swappable)
One standard bay with a fixed mechanical interface, power rail and data connector.

| Module | Mission | Sensor |
|---|---|---|
| A | Marine survey, oil sheen | RGB gimbal camera, optional polarising filter |
| B | Mangrove mapping | RGB plus multispectral |
| C | Coastal and beach check | wide RGB |
| D | Air quality and gas | CO2, particulate sensors (already flown on the earlier test airframe) |

Design target: a module swap by one person without tools beyond a hex key.

## 3. On-board compute and data flow
```
camera -> frame buffer -> detector (edge AI) -> geotag (GNSS+IMU) -> event filter
                                                         |-> local storage (full imagery stays here)
                                                         '-> alert packet (class, lat/lon, time, confidence, thumbnail)
                                                              -> LTE / telemetry link -> ranger device
```
- Compute: Jetson-class module in a low-power mode (modelled at 10 W) plus a flight controller. The flight controller does not depend on the AI computer.
- Data policy: raw imagery never leaves the aircraft unless a person retrieves it. Alerts are small and carry no bulk data.
- Failure mode: if the AI computer fails the aircraft keeps flying and logging; it simply stops alerting.

## 4. Communications
- C2 and telemetry: primary telemetry radio plus LTE where coverage exists.
- Islands and far coast: store-and-forward alerts, delivered when the link returns.

## 5. Maintenance model
"A plane you cannot repair in Al Dhafra is a plane you do not own."
- Printed parts: print files are open; a technician reprints a broken fin or fuselage section.
- Commodity parts only: standard brushless motors, ESCs, servos and LiPo/Li-ion packs.
- Failure design: fins and servo pockets are separate, replaceable parts.

## 6. Safety
Hired, qualified pilot for early flights; ground range checks; failsafe return; flights only with the required UAE authorisations. No flight over people.
