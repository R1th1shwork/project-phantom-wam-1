# Project Phantom WAM-1

*White Angel Mark-1: a small 3D-printed plane we are building by hand, in the UAE, for the UAE.*

Tatweer Hackathon, Edition 2 · Track 1: Environment · Team Project Phantom
Rithish Dharanidharan (leader) · Atheeq Ahmmed

---

## 🎬 For the judges: start here

👉 **Everything in one file: [JUDGES.md](JUDGES.md)**. It covers what is real and what is simulated, the data flow, how to run each part, and what is new.

| | |
|---|---|
| ✈️ **Flight video** | [first flight video](assets/videos/12-first-flight-sensor-payload.mp4): the borrowed plane taking off and climbing out with our sensor payload on board (PM2.5, gas, MPU-6050, GPS, DHT, BME680) |
| ▶️ **Demo video (about 2 min)** | [assets/videos/00-wam1-demo.mp4](assets/videos/00-wam1-demo.mp4): our first flight, our sensor pack, live dashboard readings, telemetry to the laptop, ground tests, our own flight controller design and printed WAM-1 parts. Every clip is real footage from our tests |
| 🧪 **What works, and who tested it** | [Testing report](docs/TESTING_REPORT.md): 4 flights of our sensor system on a borrowed plane, indoor readings, ground tests, and what real people told us |
| 📓 **How we got here** | [Logbook](LOGBOOK.md), failures included |
| 💻 **Our software** | [Mercury ground station, AI detector and flight controller firmware](phantom_software/README.md), plus a [WAM-1 VTOL simulation in Gazebo](vtol_sim/README.md). They run on sample or simulated data; see [JUDGES.md](JUDGES.md) |
| ⛔ **What is not done** | WAM-1 itself has **not flown yet**. It is our newest prototype and is still being printed |

### How to try it

1. **Watch it working:** the [demo video](assets/videos/00-wam1-demo.mp4), then the individual clips in [assets/videos](assets/README.md).
2. **Read the real data:** the outdoor flight charts and indoor dashboard readings in the [testing report](docs/TESTING_REPORT.md).
3. **Run our software** (Python 3.10+, all offline). Full steps are in [JUDGES.md](JUDGES.md#4-technical-notes-how-to-run-it):

```bash
pip install -r requirements.txt -r phantom_software/requirements.txt -r vtol_sim/requirements.txt
cd phantom_software/mercury_dashboard && python server.py --source sim   # open http://127.0.0.1:8765
```

4. **Print the tail yourself:** the X-tail fins, print-in-place flaps and tail hub are in [cad/](cad/), with print settings in the [build index](docs/BUILD_INDEX.md).

## 🔄 Changes since Milestone 3 (15 Dec)

- **Wrote up every test that came before WAM-1** in a [testing report](docs/TESTING_REPORT.md): 4 flights on a borrowed plane, our AtomRC Dolphin ground tests, the digital twin and our own flight controller.
- **Added the proof:** photos, videos and outdoor flight charts from our ground station in [assets/](assets/README.md). Phone metadata removed, number plates blurred, a clip showing our GPS position left out.
- **Added our first flight video** with the sensor payload on board, and **a 2 min demo video** made only from our real test footage.
- **Explained what our testers said and what we changed** (below).
- **Rewrote this README** around the Track 1 brief: the problem in Al Dhafra with sources, what already exists, who would run it and what it costs.
- **Wrote the story** in [behind the scenes](docs/BEHIND_THE_SCENES.md).
- **Added our software** in [phantom_software/](phantom_software/README.md): a rebuilt Mercury ground station with an alert engine, an offline AI detector, and Phantom V-1 flight controller firmware with its control math tested on a PC.
- **Added a WAM-1 VTOL simulation** in [vtol_sim/](vtol_sim/README.md): a tail-sitter version of WAM-1 flying a full mission in Gazebo. **Simulation only.**
- **Added [JUDGES.md](JUDGES.md)**, with a clear list of what is real and what is sample or simulated.

## 🧑‍🤝‍🧑 Real people tested it: what they said and what we changed

| Tester | What they found | What we changed |
|---|---|---|
| **Atheeq** (teammate) | The plane is a bit heavy | Cutting weight, and planning a 6S battery. Not tested on 6S yet |
| **My dad** | All the systems work and show data, but the wiring could come loose in flight | Designed our own flight controller board (Phantom V-1 FC) so the sensors plug into one board instead of loose jumper wires. Load test on the computer first |
| **A mentor** | Same: systems work, wiring is a risk in flight | Same fix: the board |
| **Our own ground tests** on the Dolphin | Constant vibration, sensors coming unplugged | We did not fly it. The same board is the fix |

**What we learned:** fresh eyes found the problem we had stopped seeing. We had been focused on the sensors working, not on whether they stay plugged in when the plane shakes.

---

## At a glance (Track 1: Environment)

| | |
|---|---|
| 🌊 **What we protect** | Al Dhafra's coastline, islands, mangroves, marine reserves (like Marawah, home to the world's second-largest dugong population), desert wildlife, and the farms and groundwater that keep them alive. [Sources](#-why-it-matters-the-facts) |
| ⚠️ **What threatens it** | Pollution such as gas leaks, oil sheens and waste, spotted hours or days too late. Groundwater that is about 97% saline and pumped about 20 times faster than it refills. Satellites pass on a schedule, fixed stations are too costly to put everywhere, and small multirotors land after 20 to 30 minutes |
| ✈️ **Our solution** | A small, locally built and locally repairable fixed-wing plane that carries air-quality sensors, sends the readings down live, and processes them on a laptop on the ground, so the right people get an alert early |
| 📊 **Evidence so far** | Our sensor system flew **4 test flights** on a borrowed plane, logging **about 28 minutes** of flight data, including CO₂, air pressure and airborne dust. Live NRF telemetry worked in the air. Indoor tests show live readings on our own dashboard. [See the testing report](docs/TESTING_REPORT.md) |
| 🏆 **Recognition** | Selected to showcase Project Phantom at GITEX YouthX, Expo City Dubai |
| 🛠️ **What is next** | Finish printing WAM-1, fix its centre of gravity, ground-test it, and get our own flight controller board made |

### How it reduces harm
1. **Earlier warning.** Live data from the air instead of after landing, so a leak or plume is seen while it can still be stopped.
2. **Covers more ground.** A fixed-wing plane flies further on a battery than a multirotor.
3. **Fixed here.** Printed on our own printer, with parts you can get in the UAE, so a broken plane is back in the air quickly.
4. **Data stays local.** Readings are processed on our own laptop, not sent abroad.

### Our prototypes so far

| Prototypes | Count |
|---|---|
| Built in total | **8** |
| Flown | **4** |
| Waiting for flight permission | **2** |
| Still being built | **2** (including WAM-1, our newest) |

**WAM-1 is our most recent prototype and has not flown yet.** Four of our prototypes have flown, two are waiting for permission to fly, and two (WAM-1 among them) are still being built.

## 📚 Why it matters: the facts

| Fact | Source |
|---|---|
| Marawah Marine Biosphere Reserve, in Al Dhafra, has the second-largest dugong population in the world | [Environment Agency Abu Dhabi: Sheikh Zayed Protected Areas Network](https://ead.gov.ae/en/Discover-Our-Biodiversity/Sheikh-Zayed-Protected-Areas-Network) |
| Groundwater meets about 71% of Abu Dhabi's water needs, but about 97% of it is highly or moderately saline | [EAD, reported by Gulf Today, Aug 2025](https://www.gulftoday.ae/news/2025/08/05/groundwater-meets-71-per-cent-of-abu-dhabis-total-water-needs) |
| Groundwater use in 2023 was about 20 times the natural recharge, and about 65% of water resources go to irrigation | [Same EAD report](https://www.gulftoday.ae/news/2025/08/05/groundwater-meets-71-per-cent-of-abu-dhabis-total-water-needs) |
| Abu Dhabi is using AI to tackle a soil salinity problem | [Gulf News](https://gulfnews.com/uae/environment/abu-dhabi-turns-to-artificial-intelligence-to-tackle-soil-salinity-crisis-1.500278606) |

**What that means for us:** these places are big, remote and spread out. A small plane that can fly over them, read the air and send it down live helps people see a problem while it can still be stopped.

## 🆚 What already exists, and how we are different

| What exists today | Its limit for Al Dhafra | What we do differently |
|---|---|---|
| Satellites | Pass on a schedule, and dust or cloud can block the view | We fly when needed, low, under the dust |
| Fixed air-quality stations | Too costly to put everywhere across a huge, remote region | One plane covers a line of coast or a reserve in one flight |
| Multirotor drones with gas sensors (these already exist and are sold) | Usually land after about 20 to 30 minutes | A fixed-wing plane glides, so it can cover more ground on a battery |
| Imported fixed-wing survey drones | Expensive, and repairs mean shipping parts or the plane abroad | Printed on our own printer with parts you can buy in the UAE, so a broken part is reprinted locally |

We are not the first people to put sensors on a drone. Our idea is the combination: **a cheap fixed-wing plane that is printed and repaired in the UAE, with live readings processed on a local laptop.**

## 🏗️ Who would run it, what it costs, who benefits

- **Who runs it:** a small local team, for example rangers or environment staff, with a laptop as the ground station. We have not talked to any of these organisations yet; that is our next step.
- **What it costs:** WAM-1 uses hobby parts (A2212 motor, PLA prints, Arduino sensors). We have not added up the real bill yet, so we do not give a number here. Our long-term target cost is in the business section below and is a projection, not a tested figure.
- **Who benefits:** people who need to know early that something is wrong: rangers on the reserves, fishermen, farmers watching their water and soil, and the wildlife on the coast.
- **What has to happen first:** WAM-1 has to fly, the wiring has to be fixed with our own board, and any real flight needs the proper UAE drone permits. Two of our prototypes are waiting for flight permission now.

## 📈 Market size (third-party estimates)

| Market | Size | Source |
|---|---|---|
| UAE UAV (drone) market | $160.1M in 2025, projected $393.8M by 2030 (19.7% CAGR) | [MarketsandMarkets](https://www.marketsandmarkets.com/Market-Reports/geography/unmanned-aerial-vehicles-uav-market/UAE) |
| Global drone-based air quality sensor market | $1.08B in 2024, projected $3.28B by 2032 (about 15% CAGR) | [SNS Insider, via GlobeNewswire](https://rss.globenewswire.com/news-release/2025/10/17/3168442/0/en/Drone-Based-Urban-Air-Quality-Sensor-Market-Size-to-Hit-USD-3-28-Billion-by-2032-Research-by-SNS-Insider.html) |

*These are other people's market forecasts, not our results.*

## 💼 Business vision (team projections, not tested results)

> These are **our own projections** from our pitch decks. None of them has been tested or proven yet. They show where we want to take Project Phantom, not what WAM-1 does today.

| Projection | Figure |
|---|---|
| Target cost per aircraft | About **$10,000 USD**, compared with imported enterprise VTOL drones at $25,000 to $60,000+ |
| First-year return on investment | **220%** per deployed unit (projected) |
| Payback time | Under **5 months** per deployed unit (projected) |
| Direct cost savings | **65%** compared with ground patrols and manned flyovers (projected) |
| Emissions | All-electric, so no fuel burned in flight |

**How we plan to earn:** selling complete systems (aircraft and ground station), drone-as-a-service rentals, software subscriptions for our telemetry and analytics, swappable sensor add-ons, and local maintenance and repair in the UAE.

## 🔧 Technical specs (what we have actually built and used)

| Area | Details |
|---|---|
| Test-bed flights | Volantex Ranger (borrowed), 4 flights, about 28 min of flight data, up to 150 m |
| Our airframe | AtomRC Dolphin (forward-swept wing), 2807 1100KV motor, 6S 50A ESC, 8040 prop, 6S 3500 mAh |
| Flight controller | AtomRC F405 NAVI Deluxe running INAV |
| Our own FC (designed) | Phantom V-1 FC, KiCad, Teensy 4.1 (600 MHz), 6A UBEC + 3.3 V buck, NRF24L01+PA+LNA, SBUS |
| Sensors we use | BME680 (temp, humidity, pressure, VOC), MQ-135 (gas), PMS5003 (PM1.0/2.5/10), CO₂ sensor (model to confirm) |
| Sensors on our FC design | SCD40 (CO₂), ICM-20948 IMU, M10 GPS + compass, VL53L0X laser altimeter, BME680, PMS5003, MQ-135 |
| Telemetry | Our own NRF24 radio link, live in flight |
| Ground station | Mercury dashboard and Project Phantom ground control page, processed locally on a laptop |
| Simulation | Gazebo digital twin with INAV |
| Manufacturing | Creality K2 Plus (enclosed), PLA, 0.16 mm layers |
| WAM-1 | Pusher, X-tail, A2212 1000KV, 10x4.5 prop, analog FPV, RadioLink R12F |

Full details: [testing report](docs/TESTING_REPORT.md) · [WAM-1 configuration](docs/WAM1.md) · [build index](docs/BUILD_INDEX.md)

---

## Why we are doing this

Al Dhafra is huge and quiet: coastline, islands, mangrove, marine reserves, desert and farms. It is also hard to watch. Satellites pass on a schedule and dust closes the window. A fixed station costs too much to put everywhere. A small multirotor gives you twenty or thirty minutes before it has to come down.

So the gap between something going wrong and someone knowing can be hours or days. In a gas leak or an oil sheen, that is the whole difference.

The first thing we want to see is simple: a fisherman in Al Mirfa, or a ranger on Sir Bani Yas, getting the alert **before** the damage spreads, not after. And we want the aircraft that does it to be one we built here, with parts we can get here, that a local technician can fix. A plane you cannot repair in Al Dhafra is a plane you do not own.

We are teenagers in the UAE. We do not have a lab. We have a 3D printer, a lot of failed prints, and a stubborn idea.

## What WAM-1 is

WAM-1 is our first airframe, a small pusher with an X-tail (four tail surfaces), printed in PLA on a Creality K2 Plus. It is deliberately simple: analog FPV, no landing gear, no flaps, no carbon rods. It is the cheapest thing that can teach us whether the idea works.

### WAM-1 full assembly (v38, work in progress)

Our full WAM-1 assembly (v38, FreeCAD) is still a work in progress, so it lives in our private CAD repo for now. The **PCB is not included yet** because it is still in testing.

**Parts we custom built for WAM-1:**

| Part | What it is |
|---|---|
| X-tail fins (4) | Upper and lower, left and right, v36 |
| Print-in-place flaps (4) | One per fin, no hinge to assemble |
| Fin keys (4) | Lock each fin into the hub |
| Tail hub | Holds all four fins ([cad/tail_hub](cad/tail_hub)) |
| Rear motor pod | Pusher pod for the A2212 motor and 10-inch prop, with its X-mount |
| Nose tip | Our own nose |
| Fuselage front skin | Our own front skin |
| Seam collar | Joins fuselage sections |
| Hole plugs | Close the holes in the fuselage section |

The printable fin, flap and hub files we have finished are in [cad/](cad/).

### Our software and flight stack

| Layer | What we use |
|---|---|
| Flight firmware | **INAV** (fixed-wing), on an AtomRC F405 NAVI flight controller |
| Simulation | Digital twin in **Gazebo**, running INAV |
| Our own flight controller | Phantom V-1 FC, designed in **KiCad** around a **Teensy 4.1** (not built yet) |
| Sensor computer | Arduino Uno R4 |
| Telemetry | Our own NRF24 radio link |
| Ground station | Our **Mercury** dashboard and Project Phantom ground control page, processed locally on a laptop |

The real WAM-1 is **not** a VTOL and it has **not** flown. A tail-sitter VTOL version exists only [in simulation](vtol_sim/README.md). Our sensors and electronics have flown, 4 times, on a borrowed plane: see the [testing report](docs/TESTING_REPORT.md). The longer vision (runway-free take-off, solar, swappable payloads, AI on board) is where we want to go, and nothing in this repo claims we are there.

## Our journey in pictures

<p align="center">
  <img src="assets/photos/01-notebook-sketch.jpg" width="24%" alt="First notebook sketch">
  <img src="assets/photos/02-borrowed-plane-with-sensors.jpg" width="24%" alt="Our sensors on a borrowed plane">
  <img src="assets/photos/05-dolphin-at-the-field.jpg" width="24%" alt="Our AtomRC Dolphin">
  <img src="assets/photos/09-dolphin-bay-arduino.jpg" width="24%" alt="Sensors and Arduino in the Dolphin">
  <br><em>1. The first sketch in my notebook · 2. Our sensors on a borrowed plane, which flew 4 times · 3. Our own AtomRC Dolphin · 4. Sensors and Arduino inside it</em>
</p>
<p align="center">
  <img src="assets/photos/16-phantom-v1-fc-3d.jpg" width="32%" alt="Phantom V-1 flight controller">
  <img src="assets/photos/20-k2plus-printing-tail.jpg" width="20%" alt="WAM-1 X-tail in the K2 Plus">
  <img src="assets/photos/21-printed-fin-with-servo.jpg" width="20%" alt="Printed fin with servo">
  <img src="assets/photos/26-reading-mercury-temp-humidity-gas.jpg" width="24%" alt="Live readings on the Mercury dashboard">
  <br><em>5. Our own flight controller, designed in KiCad · 6. WAM-1's X-tail printing on the Creality K2 Plus · 7. A printed fin with its servo · 8. Live sensor readings on our Mercury dashboard</em>
</p>
<p align="center">
  <img src="assets/photos/30-outdoor-flight-gcs-chart.png" width="80%" alt="Outdoor flight sensor charts">
  <br><em>Outdoor flight sensor charts from our ground station (values in the report are approximate, read off the charts).</em>
</p>

The full story is in [Behind the scenes of WAM-1](docs/BEHIND_THE_SCENES.md). Every test, with videos, is in the [testing report](docs/TESTING_REPORT.md).

## Where we really are (updated 19 Dec)

| Part | State |
|---|---|
| Our sensors and electronics | ✅ **Flown 4 times** on a borrowed Volantex Ranger. Data recovered every flight. [Testing report](docs/TESTING_REPORT.md) |
| Live telemetry | ✅ Our NRF telemetry worked in flights 3 and 4 |
| Outdoor flight sensor data | 📈 Charts from our ground station, 0 to 150 m. Values approximate, read off the charts |
| AtomRC Dolphin (our own airframe) | 🟡 Set up with F405 NAVI + INAV. Ground tests found vibration and loose sensors. Not flown |
| Phantom V-1 FC (our own flight controller) | 🟡 Designed in KiCad, tested on the computer. Not ordered yet (budget) |
| Wiring | 🔴 Could come loose in flight. The custom board is our fix |
| WAM-1 tail hub | ✅ Printed |
| WAM-1 X-tail fins (v34) | 🟡 One printed, two prints failed. Cause being worked out |
| WAM-1 rear fuselage, wing | Not printed yet |
| WAM-1 centre of gravity | 🔴 Too far back as drawn. The wing has to move aft |
| Prototypes | 8 built: 4 flown, 2 waiting for flight permission, 2 being built |
| WAM-1 flight | ⛔ Not flown yet (newest prototype, still being built) |
| Mercury ground station, AI detector | 🟡 Code runs and tests pass, on sample data. [phantom_software](phantom_software/README.md) |
| Phantom V-1 FC firmware | 🟡 Written. Control math tested on a PC. Not compiled or on a board yet |
| WAM-1 VTOL | 🔵 Simulation only, in Gazebo. [vtol_sim](vtol_sim/README.md) |

📖 **Read more:**
- [Testing report](docs/TESTING_REPORT.md): every test so far, with photos, videos and sensor readings
- [Behind the scenes of WAM-1](docs/BEHIND_THE_SCENES.md): from a notebook sketch to our own printer
- [Logbook](LOGBOOK.md): our honest day-by-day diary, failures included

## Our goals for 19 Dec, and where we got

We set these goals at the start ([GOALS.md](GOALS.md)): a printed and assembled tail, a centre of gravity worked out from real weights, ground tests on video, and a small offline demo of the alert idea. Prints failing took longer than we planned, so **WAM-1 is about a quarter printed, the weigh-in and ground tests are not done, and it has not flown.** We would rather say that than pretend. The next steps are in the [logbook](LOGBOOK.md).

## What is in this repo

```
LOGBOOK.md                   dated build log: what we tried, what broke, what we learned
GOALS.md                     measurable goals and their status
docs/TESTING_REPORT.md       every test so far: flights, sensor readings, ground tests, our own FC
docs/BEHIND_THE_SCENES.md    the story, from notebook sketch to printed plane
assets/                      photos and videos (the proof), including the demo video
cad/v34_final_fins/          final X-tail fins and flaps (STL) + K2 Plus 3MF for one fin
cad/tail_hub/                the tail hub the fins lock into (our own design)
flight_analysis/             our flight feasibility notes (29 Nov): computer estimates, nothing tested
analysis/cg_calc.py          centre of gravity and static margin from real part weights
docs/WAM1.md                 configuration and print approach
docs/PLAN.md                 plan to the final submission
docs/ARCHITECTURE.md         the longer-term idea: payloads, on-board AI, repairability
docs/BUILD_INDEX.md          version history, geometry and print settings
docs/RISKS.md                risks and what we will not claim
tests/                       tests for the CG calculator
JUDGES.md                    one-page guide for the judges: real vs simulated, data flow, how to run
phantom_software/            Mercury ground station, AI detector, Phantom V-1 FC firmware
vtol_sim/                    WAM-1 tail-sitter VTOL simulation (Gazebo, simulation only)
```

The centre of gravity calculator needs a CSV of real part weights (`name,mass_g,x_mm`), which we have not measured yet. Its tests run with `python -m pytest -q tests`.

## The bigger Project Phantom

WAM-1 is one step in a bigger idea. [Project Phantom](https://www.projectphantom.studio/) is the name of our long-term aircraft: a small fixed-wing plane with vertical lift, solar on the wings, and swappable setups for desert, coast and mountains. It is aimed at things like wildfire and methane monitoring, coastal spill detection and reforestation tracking.

That is the **vision, not what we have built.** The numbers on our website are targets. What we have actually tested is in the [testing report](docs/TESTING_REPORT.md).

Follow along: [projectphantom.studio](https://www.projectphantom.studio/) · [LinkedIn](https://www.linkedin.com/company/projectphantom) · our earlier build log: [R1th1shwork/Projectphantom](https://github.com/R1th1shwork/Projectphantom)

## Credits and licence

WAM-1 is our own custom design. The hub, fins, flaps and everything else in this repo are ours and MIT licensed (see [LICENSE](LICENSE)).

If you are a judge reading this: we would rather show you a plane that is honest about being unfinished than one that sounds finished. Thank you for reading.
