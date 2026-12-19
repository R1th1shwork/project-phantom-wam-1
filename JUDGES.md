# Project Phantom WAM-1: what we built, and the proof

Tatweer Hackathon Edition 2 · Track 1: Environment · Team: Rithish Dharanidharan (leader) · Atheeq Ahmmed · Haneen

> **Our solution:** an air-quality plane that is **built, printed and repaired in the UAE**. It carries our own sensor payload, sends the readings **live** over our own radio link, and shows them on **our own ground station**, with alerts, on a laptop. No cloud, no imported black box.
>
> **The problem it solves:** pollution over Al Dhafra's coast, reserves and farms is often found hours or days late. Satellites pass on a schedule, fixed stations cannot be everywhere, and small multirotors land after 20 to 30 minutes.

### ✅ What you can see working, in 2 minutes

| | Proof |
|---|---|
| ✈️ **Our sensor payload has flown** | 4 flights on a borrowed plane, up to about 150 m. [Watch the first flight](assets/videos/12-first-flight-sensor-payload.mp4) |
| 📡 **Live data from the air** | Our NRF24 radio link sent readings down live on flights 3 and 4 |
| 📈 **Real flight data** | Charts from our ground station: PM, CO₂, temperature, humidity and gas, from the ground up to 150 m |
| 🖥️ **Our own ground station** | Live readings and alerts on our Mercury dashboard. [Run it yourself](#7-run-it-yourself) |
| 🤖 **On-board AI, offline** | Finds boats and people in coast photos on a normal laptop CPU |
| 🛩️ **WAM-1 VTOL, in simulation** | Takes off from its tail, flies a mission and lands back on the pad in Gazebo |
| 🧠 **Our own flight controller** | Designed in KiCad. Firmware written, control math tested on a PC |
| 🖨️ **Printed here** | WAM-1 tail, fins and print-in-place flaps printed on our own K2 Plus |

**Honest status:** WAM-1 itself is still being built and has not flown. The VTOL version is simulation only. Section 10 lists exactly what is real and what is sample or simulated.

---

## 1. Watch it

<p align="center">
  <a href="assets/videos/12-first-flight-sensor-payload.mp4"><img src="assets/videos/12-first-flight-sensor-payload.jpg" width="30%" alt="First flight with our sensor payload"></a>
  <a href="assets/videos/00-wam1-demo.mp4"><img src="assets/videos/00-wam1-demo.jpg" width="60%" alt="WAM-1 demo video"></a>
  <br><em>Left: <a href="assets/videos/12-first-flight-sensor-payload.mp4">first flight with our sensor payload</a> (18 s). Right: <a href="assets/videos/00-wam1-demo.mp4">our 2 minute demo</a>, made only from real test footage.</em>
</p>

## 2. Flight proof: our payload in the air

We did not wait for our own plane to test the payload. A pilot lent us his **Volantex Ranger**, we put our sensors on board, and it flew **4 times**.

- **First flight payload:** PM2.5 dust sensor, gas sensor, MPU-6050 motion sensor, GPS, DHT and BME680.
- **Flights 1 and 2** logged to an SD card. **Flights 3 and 4** sent the data down **live** over our NRF24 radio.
- We got the data back on every flight, and improved something before the next one.

<p align="center">
  <img src="assets/photos/03-borrowed-plane-on-runway.jpg" width="32%" alt="The Ranger on the runway">
  <img src="assets/photos/02-borrowed-plane-with-sensors.jpg" width="32%" alt="Our sensor box on the wing">
  <img src="assets/photos/04-borrowed-plane-sensor-bay.jpg" width="32%" alt="Our electronics in the bay">
</p>

**Flight data from our ground station:** each sensor plotted against altitude, from the ground up to 150 m.

<p align="center">
  <img src="assets/photos/30-outdoor-flight-gcs-chart.png" width="90%" alt="Outdoor flight charts from our ground station">
</p>

The labels printed on our charts read, for example, CO₂ "BASE 405 PPM" and "PEAK: 850 PPM" at 150 m, and MQ135 "START 210" and "MAX 420" with an alert band above 300. Every other value we quote is read by eye off the charts, so it is approximate. We are still checking why CO₂ rises with height; see the [testing report](docs/TESTING_REPORT.md#outdoor-flight-sensor-charts).

## 3. Our ground station and our hardware

<p align="center">
  <img src="phantom_software/mercury_dashboard/static/dashboard_screenshot.png" width="49%" alt="Mercury ground station with alerts">
  <img src="assets/photos/26-reading-mercury-temp-humidity-gas.jpg" width="49%" alt="Real indoor readings on our dashboard">
  <br><em>Left: our rebuilt Mercury ground station, with live tiles, charts and alerts (sample data). Right: real readings from our sensors on our dashboard during an indoor test.</em>
</p>

<p align="center">
  <img src="assets/photos/05-dolphin-at-the-field.jpg" width="24%" alt="Our AtomRC Dolphin">
  <img src="assets/photos/09-dolphin-bay-arduino.jpg" width="24%" alt="Sensors and Arduino in the Dolphin">
  <img src="assets/photos/16-phantom-v1-fc-3d.jpg" width="24%" alt="Phantom V-1 flight controller">
  <img src="assets/photos/21-printed-fin-with-servo.jpg" width="24%" alt="Printed WAM-1 fin with servo">
  <br><em>Our own AtomRC Dolphin with INAV · our sensors and Arduino in its bay · our Phantom V-1 flight controller, designed in KiCad · a printed WAM-1 fin with its servo</em>
</p>

## 4. AI that runs offline, on the laptop

<p align="center">
  <img src="phantom_software/ai_detection/runs_boat/coast_boat_annotated.jpg" width="70%" alt="AI detecting a boat and people on the coast">
  <br><em>Our detector found a boat (83%) and two people in a sample coast photo, in about 35 ms on a laptop CPU, and wrote them out as alerts (<a href="phantom_software/ai_detection/runs_boat/alerts.json">alerts.json</a>).</em>
</p>

It uses a pre-trained YOLOv8n model. It finds objects such as boats and people. It does **not** yet detect oil or gas, and it has not been run on our own flight footage. [Code](phantom_software/ai_detection) · [proof of run](phantom_software/PROOF.md)

## 5. WAM-1 VTOL: the next step, in simulation

We gave WAM-1 a tail-sitting VTOL kit **in Gazebo**: two rotors on a moving gimbal at the tail. WAM-1's real control surfaces move as real joints. In the simulation it takes off from its tail, pitches over into wing-borne flight, flies a waypoint mission over a coast world, comes back to a hover and **lands 0.05 m from the pad centre**, after 68 s of simulated flight.

<p align="center">
  <img src="vtol_sim/media/photos/00_on_pad_tail_sit.jpg" width="24%" alt="On the pad">
  <img src="vtol_sim/media/photos/03_pitch_over.jpg" width="24%" alt="Pitch-over">
  <img src="vtol_sim/media/photos/04_cruise_wing_borne.jpg" width="24%" alt="Wing-borne cruise">
  <img src="vtol_sim/media/photos/08_landed_tail_pegs.jpg" width="24%" alt="Landed on the tail">
  <br><em>On the pad · pitch-over · wing-borne cruise · landed on its tail. <a href="vtol_sim/media/videos/wam1_vtol_gazebo_flight.mp4">Watch the full simulated flight</a> · <a href="vtol_sim/media/photos/mission_map_gazebo.png">mission map</a> · <a href="vtol_sim/media/gz_run.csv">telemetry CSV</a></em>
</p>

**Simulation only.** Nothing here is built. The rotor sizes and kit mass are guesses, the model has no wind or prop wash, and the pitch-up back to hover still needs tuning. Full details: [vtol_sim](vtol_sim/README.md).

## 6. How it works: data flow

```mermaid
flowchart LR
    subgraph Plane["On the plane"]
        S["Sensors<br/>BME680 · MQ-135 · PMS5003 · CO₂"] --> MCU["Arduino Uno R4<br/>(next: Teensy 4.1 on Phantom V-1 FC)"]
        MCU --> SD["SD card log<br/>(flights 1-2)"]
        MCU --> NRF["NRF24 radio<br/>(flights 3-4)"]
        CAM["FPV camera"]
    end
    NRF -- "live packets" --> RX["Ground receiver"]
    RX -- "serial JSON lines" --> BR["serial_bridge.py"]
    BR -- "POST /api/telemetry" --> SRV["Mercury server.py<br/>alert engine + history"]
    SIM["--source sim<br/>(sample flight)"] -.-> SRV
    SRV -- "live stream (SSE)" --> UI["Mercury dashboard<br/>tiles · charts · alert log"]
    CAM -. "recorded footage" .-> AI["detect.py<br/>YOLOv8n, offline on CPU"]
    AI --> AJ["alerts.json"]
    SRV --> AL["Alerts: PM2.5 high, PM10 high, gas plume"]
```

**What one telemetry frame looks like** (fields used by the Mercury server):

```json
{"lat": 24.345, "lon": 54.015, "alt_m": 120, "speed_ms": 14, "heading_deg": 90,
 "temp_c": 26.7, "humidity_pct": 58, "pressure_hpa": 1008, "gas_raw": 786,
 "pm1_0": 9, "pm2_5": 16, "pm10": 27, "co2_ppm": 450,
 "battery_v": 16.2, "rssi_dbm": -60, "sats": 12, "link_ok": true}
```

*(Example values. Temperature, humidity, gas and PM are taken from our real indoor readings. The rest are sample values.)* Alert limits are in `LIMITS` at the top of [server.py](phantom_software/mercury_dashboard/server.py).

## 7. Run it yourself

You need Python 3.10 or newer. Each part runs on its own and fully offline. Run the tests **one folder at a time**: two folders have a test file with the same name, so a single combined `pytest` run stops with a name clash.

```bash
pip install -r requirements.txt -r phantom_software/requirements.txt -r vtol_sim/requirements.txt

# 1. Mercury ground station (sample flight with a plume every 45 s)
cd phantom_software/mercury_dashboard
python server.py --host 127.0.0.1 --port 8765 --source sim
#    open http://127.0.0.1:8765 . Red alerts appear when the plume passes
python -m pytest -q tests            # 9 tests
cd ../..

# 2. AI detector on a sample coast photo
cd phantom_software/ai_detection
python detect.py --image samples/coast_boat.jpg --out runs_boat
#    writes runs_boat/coast_boat_annotated.jpg and runs_boat/alerts.json
python -m pytest -q tests            # 4 tests
cd ../..

# 3. Flight controller control math (PID, X-tail mixer, failsafe) on a PC
python phantom_software/phantom_v1_fc/tools/host_sim.py      # prints RESULT: PASS

# 4. VTOL simulation checks (the stand-alone 6-DOF model, no Gazebo needed)
python -m pytest -q vtol_sim/tests   # 14 tests

# 5. Centre of gravity calculator
python -m pytest -q tests            # 2 tests
```

We ran all of the above on 19 Dec: 33 tests passed and the host simulation printed `PASS`. The flight controller C++ is written for PlatformIO (`pio run -e teensy41`) but has **not been compiled yet**. The full Gazebo run needs Gazebo Sim installed; see [vtol_sim/gazebo](vtol_sim/gazebo/README.md).

## 8. What is new in our approach

We are not the first people to put sensors on a drone. Multirotor gas sniffers and imported survey drones already exist. What is ours:

1. **A plane you can print and fix in the UAE.** The X-tail fins have **flaps that print in place**, with no hinge to assemble ([cad/v34_final_fins](cad/v34_final_fins), [flap check](docs/flap_motion_proof.png)). A broken part is reprinted on our own K2 Plus, not shipped abroad.
2. **Everything stays local.** Sensors go over our own NRF24 link to a laptop, and the dashboard and AI run offline on that laptop ([phantom_software](phantom_software)). No cloud, no data leaving the country.
3. **Fixed-wing range with a road to runway-free take-off.** The same WAM-1 airframe, with its real control surfaces, flies a full tail-sitter mission in Gazebo ([vtol_sim](vtol_sim/README.md)). That is simulation, not hardware.
4. **Our own flight controller**, designed around what our testers found. Loose wiring was the main risk they saw, so the sensors plug into one board ([Testing report, Part 5](docs/TESTING_REPORT.md), [firmware](phantom_software/phantom_v1_fc)).

## 9. Real people tested it: what we learned and changed

| What we found | Who found it | What we changed |
|---|---|---|
| The plane is a bit heavy | Atheeq | Cutting weight, planning a 6S battery (not tested on 6S yet) |
| Wiring could come loose in flight | My dad, a mentor | Designed the Phantom V-1 FC board so sensors plug into one board |
| Vibration and sensors unplugging | Our Dolphin ground tests | Did not fly the Dolphin. Same board is the fix |
| Fin prints failing | Our printer | Simplified the fin from two pieces to one (v31 to v34). Two v34 prints still failed; cause being worked out |

## 10. What is real, and what is sample or simulated

| Part | Status | What it is based on | Where to see it |
|---|---|---|---|
| Our sensor payload on a borrowed Volantex Ranger (first flight: PM2.5, gas, MPU-6050, GPS, DHT, BME680; NDIR CO₂ on the charted flight) | ✅ **Real, flown 4 times** | Real flights, up to about 150 m | [first flight video](assets/videos/12-first-flight-sensor-payload.mp4) · [Testing report, Part 1](docs/TESTING_REPORT.md) · [photos](assets/photos) |
| Live NRF24 telemetry in flight | ✅ **Real** (flights 3 and 4) | Real flights | [Testing report](docs/TESTING_REPORT.md) |
| Outdoor flight sensor charts | ✅ **Real data**, values approximate | Read off our ground station's charts | [assets/photos/30 to 34](assets/README.md) |
| Indoor sensor readings on the dashboard | ✅ **Real** | Our videos of the live dashboard | [Demo video](assets/videos/00-wam1-demo.mp4) · [clips](assets/README.md) |
| AtomRC Dolphin with F405 NAVI + INAV | ✅ **Real hardware, ground tested only**. Not flown (vibration, loose sensors) | Ground tests | [Testing report, Part 3](docs/TESTING_REPORT.md) · videos 03 to 11 |
| WAM-1 full assembly (v38) | 🟡 **Work in progress**, kept in our private CAD repo. PCB not included yet (still in testing). [List of our custom-built parts](README.md#wam-1-full-assembly-v38-work-in-progress) | Our FreeCAD assembly | [README](README.md#wam-1-full-assembly-v38-work-in-progress) |
| WAM-1 printed parts (tail hub, one fin) | ✅ **Real prints**. About a quarter of the plane is printed. Two fin prints failed | Our Creality K2 Plus | [cad/](cad/) · [logbook](LOGBOOK.md) |
| **Mercury ground station** (code in this repo) | 🟡 **Runs for real, on sample data**. `--source sim` makes up a demo flight with a fake plume every 45 s. It can also take real frames from a serial port or a replay file. The page shows `source: sim` when the data is simulated | Rebuilt this week. Not yet connected to our real radio packets | [phantom_software/mercury_dashboard](phantom_software/mercury_dashboard) · [screenshot](phantom_software/mercury_dashboard/static/dashboard_screenshot.png) |
| **AI detector** | 🟡 **Runs for real, on sample photos**. A pre-trained YOLOv8n model finds boats and people. It does **not** detect oil sheen or gas. We have not trained our own model | Sample coast photos, not our own flight footage | [phantom_software/ai_detection](phantom_software/ai_detection) · [proof](phantom_software/PROOF.md) |
| **Phantom V-1 flight controller firmware** (Teensy 4.1, C++) | 🟡 **Written, not compiled, not on a board**. The control math (PID, mixer, failsafe) was tested on a PC with a Python copy | PC simulation | [phantom_software/phantom_v1_fc](phantom_software/phantom_v1_fc) |
| Phantom V-1 flight controller board | 🟡 **Designed in KiCad, not made** (budget) | Design files and renders | [Testing report, Part 5](docs/TESTING_REPORT.md) |
| **WAM-1 VTOL (tail-sitter)** | 🔵 **Simulation only**. Nothing built. No wind, no prop wash. Rotor sizes and kit mass are guesses, and the pitch-up back to hover still needs tuning | Gazebo Sim, with our real WAM-1 meshes | [vtol_sim/](vtol_sim/README.md) · [sim video](vtol_sim/media/videos/wam1_vtol_gazebo_flight.mp4) |
| Business numbers (cost, ROI) | 🔵 **Projections**, not tested | Our pitch decks | [README](README.md#-business-vision-team-projections-not-tested-results) |

## 11. Partnership

We do not have a proven partnership with a local Al Dhafra entity, so we are **not claiming the bonus**.

## 12. Where to read more

[README](README.md) · [Testing report](docs/TESTING_REPORT.md) · [Logbook](LOGBOOK.md) · [Behind the scenes](docs/BEHIND_THE_SCENES.md) · [Phantom software](phantom_software/README.md) · [VTOL simulation](vtol_sim/README.md)
