# For the judges: everything in one place

Project Phantom WAM-1 · Tatweer Hackathon Edition 2 · Track 1: Environment
Team: Rithish Dharanidharan (leader) · Atheeq Ahmmed

**In one line:** a small plane, printed and repaired in the UAE, that carries air-quality sensors over Al Dhafra's coast and reserves and sends the readings live to a laptop on the ground, so the right people get an alert early.

**The honest headline:** our sensors and radio link have flown 4 times on a borrowed plane. WAM-1, our own printed plane, is still being built and **has not flown**. The VTOL version exists **only in simulation**.

---

## 1. What is real, and what is sample or simulated

| Part | Status | What it is based on | Where to see it |
|---|---|---|---|
| Sensor pack (BME680, MQ-135, PMS5003, CO₂) on a borrowed Volantex Ranger | ✅ **Real, flown 4 times** | Real flights, up to about 150 m | [first flight video](assets/videos/12-first-flight-sensor-payload.mp4) · [Testing report, Part 1](docs/TESTING_REPORT.md) · [photos](assets/photos) |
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

## 2. Hardware proof (photos and videos)

- ✈️ **[First flight with our sensor payload](assets/videos/12-first-flight-sensor-payload.mp4)** (18 s): the borrowed plane taking off and climbing out with our sensors on board (PM2.5, gas, MPU-6050 motion sensor, GPS, DHT and BME680).
- ▶️ **[Demo video, about 2 min](assets/videos/00-wam1-demo.mp4)**: cut only from our real test footage, with captions. It includes the flight.
- **Every clip on its own:** [assets/videos](assets/README.md). These show the live dashboard with a cup over the sensors, the laptop receiving data, the Dolphin with all systems on, ground tests, and the K2 Plus printing.
- **Photos:** [assets/photos](assets/README.md). They show the borrowed plane with our sensors, the Dolphin's sensor bay, our flight controller in KiCad, printed WAM-1 fins and outdoor flight charts.
- **Real people who tested it**, and what we changed because of them: [README](README.md#-real-people-tested-it-what-they-said-and-what-we-changed).

## 3. How it works: data flow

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

## 4. Technical notes: how to run it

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

## 5. What is new in our approach

We are not the first people to put sensors on a drone. Multirotor gas sniffers and imported survey drones already exist. What is ours:

1. **A plane you can print and fix in the UAE.** The X-tail fins have **flaps that print in place**, with no hinge to assemble ([cad/v34_final_fins](cad/v34_final_fins), [flap check](docs/flap_motion_proof.png)). A broken part is reprinted on our own K2 Plus, not shipped abroad.
2. **Everything stays local.** Sensors go over our own NRF24 link to a laptop, and the dashboard and AI run offline on that laptop ([phantom_software](phantom_software)). No cloud, no data leaving the country.
3. **Fixed-wing range with a road to runway-free take-off.** The same WAM-1 airframe, with its real control surfaces, flies a full tail-sitter mission in Gazebo ([vtol_sim](vtol_sim/README.md)). That is simulation, not hardware.
4. **Our own flight controller**, designed around what our testers found. Loose wiring was the main risk they saw, so the sensors plug into one board ([Testing report, Part 5](docs/TESTING_REPORT.md), [firmware](phantom_software/phantom_v1_fc)).

## 6. What we learned from testing, and what changed

| What we found | Who found it | What we changed |
|---|---|---|
| The plane is a bit heavy | Atheeq | Cutting weight, planning a 6S battery (not tested on 6S yet) |
| Wiring could come loose in flight | My dad, a mentor | Designed the Phantom V-1 FC board so sensors plug into one board |
| Vibration and sensors unplugging | Our Dolphin ground tests | Did not fly the Dolphin. Same board is the fix |
| Fin prints failing | Our printer | Simplified the fin from two pieces to one (v31 to v34). Two v34 prints still failed; cause being worked out |

## 7. Partnership

We do not have a proven partnership with a local Al Dhafra entity, so we are **not claiming the bonus**.

## 8. Where to read more

[README](README.md) · [Testing report](docs/TESTING_REPORT.md) · [Logbook](LOGBOOK.md) · [Behind the scenes](docs/BEHIND_THE_SCENES.md) · [Phantom software](phantom_software/README.md) · [VTOL simulation](vtol_sim/README.md)
