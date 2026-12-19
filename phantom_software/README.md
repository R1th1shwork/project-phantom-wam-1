# Phantom Software (new, separate from the GitHub repo)

These files are new and local only. Nothing was changed in the existing WAM-1
repo and nothing was pushed to GitHub. Review the code first, then you decide
what to add to the repo.

## Folder map

```
phantom_software/
  requirements.txt
  ai_detection/          AI image detector (YOLOv8n ONNX, runs offline on CPU)
    detect.py             detector + drawing + alert JSON
    models/yolov8n.onnx   pre-trained model file (12.8 MB)
    samples/              test photos (coast_boat.jpg, coast_crop.jpg, bus.jpg)
    runs*/                proof output: annotated image + alerts.json
    tests/test_detect.py  unit tests for letterbox / NMS / decode
  mercury_dashboard/     ground station dashboard (rebuilt from scratch)
    server.py             HTTP server + SSE live stream + simulator + alert engine
    serial_bridge.py      Teensy serial JSON lines (or replay file) -> server POST
    static/               index.html, style.css, app.js (no external libraries)
    tests/test_mercury.py tests for alerts, simulator, HTTP API
  phantom_v1_fc/         Phantom V-1 flight controller for Teensy 4.1
    platformio.ini        Teensy 4.1 build config
    include/, src/        PID, AHRS, mixer, failsafe, IMU/RC sensors, telemetry, main loop
    tools/host_sim.py     Python mirror of the same control math, for test on PC
```

## 1. Mercury Ground Station

Recreates the ground-station idea: live sensor readings, charts and alerts on a
laptop, fully local.

Run:

```
cd mercury_dashboard
python server.py --host 127.0.0.1 --port 8765 --source sim
```

Open `http://127.0.0.1:8765` in a browser. With `--source sim` a demo flight
over the Al Mirfa coast sends 5 frames per second and passes through a gas/PM
plume every 45 seconds, so you can see the red alerts. Use `--source idle` for
real data only, then send frames with `serial_bridge.py` or `POST /api/telemetry`.

API: `/api/health`, `/api/latest`, `/api/history?n=300`, `/api/alerts`,
`/api/stream` (SSE), `POST /api/telemetry`.

Sensor fields: lat, lon, alt_m, speed_ms, heading_deg, temp_c, humidity_pct,
pressure_hpa, gas_raw, pm1_0, pm2_5, pm10, co2_ppm, battery_v, rssi_dbm, sats,
link_ok. Alert limits are in `LIMITS` at the top of `server.py`.

Note: this is a rebuild written from the README description, not a copy of any
old Mercury code (that code is not in this workspace). The field names and
limits can be matched to the real Arduino/NRF packet format later.

## 2. AI image detector

Uses a pre-trained YOLOv8n neural network (80 COCO classes) through
`onnxruntime` on CPU. It is not trained on WAM-1 data and it does not detect oil
sheen or gas by itself; it detects objects like boats, people, cars and birds.
Those become alert packets (`alerts.json`).

Run:

```
cd ai_detection
python detect.py --image samples/coast_boat.jpg --out runs_boat
```

Output: `*_annotated.jpg` with boxes, `alerts.json` with every detection.

## 3. Phantom V-1 FC (Teensy 4.1)

Control loop: IMU @ 1 kHz -> complementary AHRS -> angle P loop @ 250 Hz ->
rate PID loop @ 500 Hz -> X-tail / quad-plane mixer -> PWM. Failsafe latches on
RC loss (500 ms), low battery (13.6 V) or stale IMU, and releases only after
1 s healthy. Telemetry goes out as one JSON line over USB serial at 10 Hz.

Status:
- The C++ is written for PlatformIO (`pio run -e teensy41`) but was **not
  compiled** here (no PlatformIO / Teensy toolchain on this machine).
- The PID, mixer and failsafe math was run on the PC with `tools/host_sim.py`
  (PASS). Run it with `python tools/host_sim.py`.
- Sensor notes: ICM-20948 init/read is implemented over I2C. RC input is PWM
  bench code; SBUS on Serial2 is marked TODO. Environmental drivers (SCD40,
  BME680, PMS5003, MQ-135), GPS and NRF24 are placeholders in `envRead()`.

## Tests

```
cd ai_detection && python -m unittest discover -s tests -v
cd mercury_dashboard && python -m unittest discover -s tests -v
cd phantom_v1_fc && python tools/host_sim.py
```
