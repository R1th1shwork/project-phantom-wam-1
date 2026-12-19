# Proof of run (19 Dec 2026, this machine)

All commands ran from `C:\Users\rithi\Documents\WAM-1\phantom_software`.
Nothing in the existing repo files was changed and nothing was pushed.

## 1. AI image detector — ran on CPU, real detections

Command:

```
cd ai_detection
python detect.py --image samples/coast_boat.jpg --out runs_boat
```

Output:

```
image: samples\coast_boat.jpg (1392x752)
model: YOLOv8n ONNX (COCO, 80 classes), CPU onnxruntime
inference: 34.8 ms
detections: 3 -> {'boat': 1, 'person': 2}
  boat          83.3%  box=[571.1, 285.6, 985.4, 536.9]
  person        67.3%  box=[849.2, 386.6, 875.9, 449.1]
  person        60.0%  box=[886.1, 376.5, 914.3, 444.0]
alerts: 3
annotated: runs_boat\coast_boat_annotated.jpg
json: runs_boat\alerts.json
```

Second test (a crop of the mangrove coast photo, `samples/coast_crop.jpg`):

```
detections: 4 -> {'boat': 2, 'person': 2}
  boat          86.0%  box=[205.6, 226.3, 444.8, 299.1]
  boat          77.6%  box=[878.5, 338.3, 1059.6, 493.5]
  person        38.6%  box=[323.1, 243.3, 340.2, 268.6]
  person        30.8%  box=[331.9, 246.5, 350.0, 267.3]
alerts: 4
```

Third test (standard Ultralytics `bus.jpg`): 5 detections, `{'person': 4, 'bus': 1}`.
The full mangrove aerial `coast_test.jpg` gave 0 detections at conf 0.25
(boats are tiny from that height); the crop gave the results above.

Unit tests: `Ran 4 tests ... OK`.

The model is pre-trained YOLOv8n (COCO 80 classes), downloaded from
`huggingface.co/Kalray/yolov8` into `models/yolov8n.onnx` (12.8 MB).
It detects objects, not oil sheen. Training a custom sheen detector needs a
labelled dataset and is not done.

## 2. Mercury dashboard — server ran, live data + alerts

Command:

```
cd mercury_dashboard
python server.py --host 127.0.0.1 --port 8765 --source sim
```

Checks while it was running:

```
GET /api/health  -> {"ok": true, "name": "Mercury Ground Station", "frames": 68, "source": "sim", ...}
GET /            -> 200
GET /static/app.js -> 200
GET /api/stream  -> event: telemetry  data: {... "frame": 70 ...}
GET /api/alerts  -> pm10_high (frame 180), pm25_high (frame 181), gas_plume (frame 182)
```

Plume frame sample from `/api/history`:

```
{'frame': 199, 'co2_ppm': 768.0, 'pm2_5': 74.0, 'pm10': 118.2, 'gas_raw': 427.0,
 'alerts': ['pm25_high', 'pm10_high', 'gas_plume']}
```

Unit tests: `Ran 9 tests ... OK` (alert engine, simulator, HTTP GET/POST, bad input).

The page was opened in the browser at `http://127.0.0.1:8765`; screenshot:
`mercury_dashboard/static/dashboard_screenshot.png` (live pill, sensor tiles,
3 charts, alert log with gas plume, PM2.5 and PM10 alerts).

## 3. Phantom V-1 FC — control logic ran on PC (C++ not compiled here)

Command:

```
cd phantom_v1_fc
python tools/host_sim.py
```

Output:

```
== PID rate step: 0 -> 50 deg/s ==
final rate: 50.00 deg/s  peak: 52.61  overshoot: 5.2%  settle(+-5%): 0.42 s

== Attitude hold: pitch 0 -> 10 deg ==
final pitch: 10.01 deg  final rate: -0.08 deg/s

== Mixer (X-tail) ==
elevator 0.5 + rudder 0.2 -> servos [0.7, 0.3, 0.3, 0.7]

== Mixer (quad X) ==
thr 0.5, roll 0.1, pitch 0.05, yaw -0.02 -> motors [0.43, 0.67, 0.53, 0.37]

== Failsafe ==
normal=False  rc_lost=True  after_1s_ok=True  released=False  low_batt=True

RESULT: PASS
```

`tools/host_sim.py` is a Python copy of the C++ PID, mixer and failsafe math.
The C++ sources (`src/*.cpp`, `include/*.h`, `platformio.ini`) were not
compiled because this machine has no PlatformIO or Teensy toolchain.
Not yet written: SBUS parser, environmental sensor drivers, GPS, NRF24.
