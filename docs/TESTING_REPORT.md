# 🧪 WAM-1 Testing Report

*Every test we have done on the way to WAM-1: what we did, what we saw, what we changed.*

Team Project Phantom · Rithish Dharanidharan (leader) · Atheeq Ahmmed · Haneen
Tatweer Hackathon, Edition 2 · Track 1: Environment

> **Our rule:** we only write down what we actually did or what you can see in our photos and videos. Anything we still need to check is marked **(to confirm)**. Anything we want to do but have not done is called a **goal**.
>
> All photos and videos are in [`assets/`](../assets/). Click any video thumbnail to open the clip.
>
> Some of this comes from our earlier write-up in our other repo, [R1th1shwork/Projectphantom](https://github.com/R1th1shwork/Projectphantom).

---

## Quick summary

| # | Test | Where | Result |
|---|---|---|---|
| 1 | Flights 1 and 2: our sensors on a borrowed Volantex Ranger, data saved to SD card | Real flight | ✅ Flew, data recovered |
| 2 | Flights 3 and 4: live NRF telemetry and more sensors | Real flight | ✅ Flew, telemetry worked |
| 2b | Outdoor flight sensor charts (PM, CO₂, temperature, humidity, MQ135 vs altitude) | Real flight | 📈 Charts from our ground station. Values approximate, read off the charts |
| 3 | Mercury dashboard: live sensor readings on a laptop (indoor) | Indoor ground test | ✅ Live readings (real numbers below) |
| 4 | Ground control screen with GPS, environment and signal (indoor) | Indoor ground test | ✅ Working (real numbers below) |
| 5 | AtomRC Dolphin with F405 NAVI and INAV, ground tests | Ground | ⚠️ Constant vibration, sensors coming unplugged |
| 6 | Digital twin in Gazebo with INAV | Computer | ✅ Done |
| 7 | Our own flight controller, Phantom V-1 FC, in KiCad (Uno → R4 → Teensy 4.1) | Computer | ✅ Digitally tested. Not ordered yet (budget) |
| 8 | FPV camera feed processed locally on a laptop | Ground | ✅ Working |
| 9 | Working core checked by real people (Milestone 3) | Bench | ✅ Systems work. Wiring could come loose in flight |
| 10 | WAM-1 printed airframe | 3D printer | 🟡 About a quarter printed. Not flown |

**Our prototypes:** 8 built, 4 flown, 2 waiting for permission to fly, 2 still being built. **WAM-1 is our newest prototype and has not flown yet.** Our sensors and electronics have also flown **4 times on a borrowed plane**, and neither has the Dolphin.

---

## Part 1: Flight tests on a borrowed plane

We did not have our own plane yet, but we wanted to know if our system works in real air, not just on a desk. A pilot here in the UAE lent us his **Volantex Ranger**, a high-wing trainer. We put our system on board and he flew it.

<p align="center">
  <img src="../assets/photos/03-borrowed-plane-on-runway.jpg" width="32%" alt="Borrowed Volantex Ranger on the runway">
  <img src="../assets/photos/02-borrowed-plane-with-sensors.jpg" width="32%" alt="Our sensor box on top of the wing">
  <img src="../assets/photos/04-borrowed-plane-sensor-bay.jpg" width="32%" alt="Our electronics inside the borrowed plane">
  <br><em>The borrowed Ranger at the field, our sensor box on top of the wing, and our wiring inside the bay.</em>
</p>

▶️ **Flight video:** [our first flight with the sensor payload on board](../assets/videos/12-first-flight-sensor-payload.mp4) (18 s, take-off and climb-out). The payload on that flight: PM2.5 sensor, gas sensor, MPU-6050 motion sensor, GPS, DHT and BME680.

### Flights 1 and 2: data on an SD card
From our earlier flight log ([Projectphantom](https://github.com/R1th1shwork/Projectphantom#-real-world-flight-validation-logs-the-ranger-test-bed)):

| Item | What we recorded |
|---|---|
| Airframe | Volantex Ranger (borrowed) |
| Flights | 2 successful flights |
| Time per flight | 6 to 7 minutes |
| Highest altitude | Up to 150 m |
| Where the data went | The flight controller's Blackbox (SD card) |
| What we got back | GPS altitude, IMU accelerometer data, BME680 readings (temperature, gas resistance) and our PM/MQ sensor readings |

📺 Flight video: [our LinkedIn post with the flight footage](https://www.linkedin.com/posts/projectphantom_it-flew-and-this-time-it-flew-the-way-we-activity-7468760103798726656-L-lo)

**What we learned:** saving to the card works, but we only see the data after landing. We wanted it live.

### Flights 3 and 4: live telemetry and more sensors
- Data sent live to the ground with our **NRF radio telemetry**.
- **More sensors** on board *(to confirm: which ones were added)*.
- ✅ Both flights proved the telemetry and the extra sensors worked in the air.
- Every flight we got all the data, and every flight we improved something before the next one.

### Outdoor flight sensor charts

These charts were exported from our ground control station after the outdoor flight test. They plot each sensor against altitude, from the ground up to 150 m.

<p align="center">
  <img src="../assets/photos/31-flight-chart-particulates.png" width="49%" alt="Particulate density vs altitude">
  <img src="../assets/photos/32-flight-chart-co2.png" width="49%" alt="NDIR CO2 concentration vs altitude">
  <img src="../assets/photos/33-flight-chart-temp-humidity.png" width="49%" alt="Temperature and humidity vs altitude">
  <img src="../assets/photos/34-flight-chart-mq135.png" width="49%" alt="MQ135 air quality index vs altitude">
  <br><em>Outdoor flight, ground control station charts: particulate matter, NDIR CO₂, temperature and humidity, MQ135 air quality index. All four together: <a href="../assets/photos/30-outdoor-flight-gcs-chart.png">30-outdoor-flight-gcs-chart.png</a>.</em>
</p>

#### Approximate values read from the ground station charts

> ⚠️ **Read this first.** Every number below was **read by eye off the charts above**, so each one is approximate (marked **~**). Labels printed on the charts themselves are quoted as they appear. Please treat these as estimates, not measurements.

| Sensor | At ground (0 m) | Around 75 m | At 150 m | Labels printed on the chart |
|---|---|---|---|---|
| PM2.5 (µg/m³) | ~16 | ~28 | ~100 (goes past the top of the chart) | |
| PM5 (µg/m³) | ~20 | ~30 | ~100 | "PM5 58 µg/m³" |
| PM10 (µg/m³) | ~14 | ~22 | ~75 | "PM10 35 µg/m³" |
| CO₂, NDIR sensor (ppm) | ~405 | ~570 | ~850 | "BASE 405 PPM", "PEAK: 850 PPM" at 150 m |
| Temperature (°C) | ~39 | ~33 | ~27 | "TEMP 37.6°C" |
| Relative humidity (%) | ~65 | ~50 | ~35 | "RH 41%" |
| MQ135 air quality index | ~210 | ~310 | ~420 | "START 210 AQI", "MAX 420 AQI", alert band above 300 |

**What we are still checking about these charts:**
- Which CO₂ sensor this was (SCD40 or another NDIR sensor), and its units.
- Why CO₂ rises so much with height. Outdoor CO₂ is normally fairly even over 150 m, so this could be the sensor warming up, the plane's own exhaust or electronics, or a calibration issue. We want to understand it before drawing any conclusions.
- Why particulate readings jump sharply near 150 m.
- Which of the 4 flights this was, and the date.
- How the MQ135 "AQI" number is calculated (the MQ135 is not calibrated to a standard AQI).

**Flight data logged:** about 28 minutes across the 4 flights, including CO₂, air pressure and airborne dust readings (from our pitch deck).

---

## Part 2: Indoor ground test sensor readings (real numbers from our videos)

We built a live dashboard called **Mercury (Environmental Monitoring System)** that shows the sensor data on a laptop. The numbers below are copied straight from what is on screen in our videos. These are **indoor ground tests**, a different test from the outdoor flights. They are not in-flight readings.

### Test A: Mercury dashboard, sensor bay covered with a cup
In this clip we put a clear cup over the sensor bay of the plane and watched the dashboard.

<p align="center">
  <a href="../assets/videos/01-mercury-dashboard-sensor-test.mp4"><img src="../assets/videos/01-mercury-dashboard-sensor-test.jpg" width="45%" alt="Video: Mercury dashboard sensor test"></a>
  <img src="../assets/photos/26-reading-mercury-temp-humidity-gas.jpg" width="45%" alt="Mercury reading: 25.9 C, 39 percent, gas 778">
  <br><em>▶ Click the left picture for the video. Right: a frame from it.</em>
</p>

| Reading | Value on screen | Notes |
|---|---|---|
| Temperature | 25.9 °C | |
| Humidity | 39 % | |
| Gas level | 778, then 797 later in the clip | Raw MQ sensor value. The dashboard itself says it is **not calibrated** to ppm |
| PM2.5 | 16 | Dashboard bar shows "moderate" range |
| PM10 | 27 | |
| Mercury status | "Caution" | Mercury AI analysis said air quality or gas response was slightly elevated |

<p align="center"><img src="../assets/photos/27-reading-mercury-pm.jpg" width="60%" alt="Mercury PM2.5 16 and PM10 27"></p>

### Test B: Mercury dashboard, second session

<p align="center">
  <a href="../assets/videos/06-mercury-live-temperature-humidity.mp4"><img src="../assets/videos/06-mercury-live-temperature-humidity.jpg" width="45%" alt="Video: Mercury live temperature and humidity"></a>
  <img src="../assets/photos/28-reading-mercury-second-test.jpg" width="45%" alt="Mercury reading: 26.8 C, 58 percent">
</p>

| Reading | Value on screen |
|---|---|
| Temperature | 26.7 °C, then 26.8 °C |
| Humidity | 58 % |
| Gas level (raw MQ) | 786 |

### Test C: Project Phantom ground control screen
Our ground control page shows GPS, environment readings, signal strength and a packet log.

<p align="center"><img src="../assets/photos/29-reading-ground-control-env-panel.jpg" width="70%" alt="Ground control environment panel"></p>

| Reading on screen | Value | What we think it is |
|---|---|---|
| 483 | 483 | CO₂ in ppm *(to confirm: label is blurry in the video)* |
| 32.9 | 32.9 °C | Temperature *(to confirm)* |
| 47 | 47 % | Humidity *(to confirm)* |
| 11.6 / 26.7 | 11.6 / 26.7 | PM2.5 / PM10 *(to confirm)* |
| Signal | −78 | Radio signal strength *(to confirm unit)* |
| GPS | 2 satellites, no fix yet | Indoors |

*(We left the GPS position out of this report on purpose, and did not upload that clip, because it shows where we were.)*

### Sensor readings still to add
- [ ] SCD40 CO₂ readings with the label clearly visible
- [ ] Next flights: upload the log file (CSV) alongside the charts
- [ ] BME680 readings (temperature, humidity, pressure, VOC)
- [ ] A clean-air vs. covered-sensor comparison with times

---

## Part 3: Our own airframe, the AtomRC Dolphin (F405 + INAV)

After four flights we knew we could not keep borrowing someone else's plane.

<p align="center">
  <img src="../assets/photos/05-dolphin-at-the-field.jpg" width="32%" alt="AtomRC Dolphin at the field">
  <img src="../assets/photos/08-dolphin-inav-setup.jpg" width="32%" alt="Setting up INAV on the Dolphin">
  <img src="../assets/photos/09-dolphin-bay-arduino.jpg" width="32%" alt="Arduino and sensors inside the Dolphin">
  <br><em>The Dolphin at the field, setting up INAV, and our sensors and Arduino in the bay.</em>
</p>

| Part | What we used |
|---|---|
| Airframe | AtomRC Dolphin (forward-swept wing, lots of space inside for sensors), imported from China |
| Flight controller | AtomRC F405 NAVI Deluxe |
| Firmware | INAV (fixed wing) |
| Data computer | Arduino Uno, later Arduino Uno R4 |
| Motor / ESC / prop | 2807 1100KV, 6S 50A ESC, 8040 two-blade prop |
| Battery | 6S 3500 mAh |
| Sensors | BME680, MQ-135, PM sensor |

We set it up slowly: soldering, INAV setup, servo centering and matching the control surfaces.

<p align="center">
  <img src="../assets/photos/10-dolphin-bay-wiring.jpg" width="48%" alt="Soldering inside the Dolphin">
  <img src="../assets/photos/11-dolphin-with-laptop.jpg" width="30%" alt="Dolphin with laptop">
</p>

### Ground tests ⚠️

<p align="center">
  <a href="../assets/videos/03-dolphin-systems-on.mp4"><img src="../assets/videos/03-dolphin-systems-on.jpg" width="32%" alt="Video: Dolphin systems on"></a>
  <a href="../assets/videos/07-dolphin-ground-test-a.mp4"><img src="../assets/videos/07-dolphin-ground-test-a.jpg" width="32%" alt="Video: Dolphin ground test"></a>
  <a href="../assets/videos/11-dolphin-battery-and-radio.mp4"><img src="../assets/videos/11-dolphin-battery-and-radio.jpg" width="32%" alt="Video: Dolphin battery and radio"></a>
  <br><em>▶ Click to play. More clips: <a href="../assets/videos/04-dolphin-systems-on-vertical.mp4">04</a>, <a href="../assets/videos/05-dolphin-and-ground-station.mp4">05</a>, <a href="../assets/videos/08-dolphin-ground-test-b.mp4">08</a>, <a href="../assets/videos/02-laptop-receiving-data.mp4">02</a>.</em>
</p>

| Problem | What we saw | What it meant |
|---|---|---|
| Vibration | **Constant vibration** during ground testing | Bad for sensor readings and the electronics |
| Unplugged sensors | Sensors came **unplugged** during ground tests | Our wiring and connectors were not good enough |

These two problems are why we designed our own flight controller (Part 5). Our testers later told us the same thing: the wiring could come loose in flight.

**The Dolphin has not flown yet.**

---

## Part 4: Digital twin (Gazebo + INAV)

Before risking the real plane, we tested on the computer.

- We built a **digital twin** of the plane in **Gazebo** (a robot and vehicle simulator).
- The flight software was **INAV**, the same firmware as on the F405.
- We used it for digital testing before risking real hardware.

### What we were aiming for (goals, not results)
- Autonomous flight for about **1 hour** *(goal, to confirm)*
- Speeds up to **220 km/h** *(goal, to confirm)*
- **Vertical take-off** and **belly landing** *(goal, to confirm)*

None of these have been done on a real flight.

### Evidence from the digital twin

📷 **Coming soon:** screenshots, a screen recording of a simulated flight, and the INAV / Gazebo setup files. We will add them here as soon as they are uploaded.

| What | Status |
|---|---|
| Gazebo world and plane model | To add |
| INAV settings used in the simulation | To add |
| Screen recording of a simulated flight | To add |
| Flight log from the simulation | To add |

---

## Part 5: Our own flight controller, Phantom V-1 FC (KiCad)

The vibration and loose sensors showed us we needed one board that fits our system exactly. So we designed our own.

<p align="center">
  <img src="../assets/photos/15-phantom-v1-fc-pcb-layout.jpg" width="60%" alt="Phantom V-1 FC PCB layout">
  <br><em>Phantom V-1 FC v1.0 board layout in KiCad.</em>
</p>
<p align="center">
  <img src="../assets/photos/16-phantom-v1-fc-3d.jpg" width="48%" alt="Phantom V-1 FC 3D view">
  <img src="../assets/photos/14-teensy-fc-schematic.jpg" width="48%" alt="Teensy 4.1 flight controller schematic">
  <br><em>3D view of the board, and the schematic.</em>
</p>

### How it grew
| Step | Brain | Note |
|---|---|---|
| 1 | Arduino Uno | Where we started |
| 2 | Arduino Uno R4 | Our data computer on the Dolphin |
| 3 | Teensy 4.1 (600 MHz) | For the final board |

### What is on the board (from our schematic)
| Part | What it does |
|---|---|
| Teensy 4.1 | Flight control, sensor fusion, navigation |
| 6A UBEC (5 V) + 3.3 V buck | Clean power for servos and sensors |
| NRF24L01+PA+LNA | Telemetry radio |
| RadioLink R12F (SBUS) | Manual control |
| ICM-20948 | 9-axis IMU |
| M10-5883 | GPS and compass |
| VL53L0X | Laser height sensor |
| SCD40 | CO₂ |
| BME680 | Temperature, humidity, pressure, VOC |
| PMS5003 | PM1.0 / PM2.5 / PM10 |
| MQ-135 | Gas |

- **Digitally tested: ✅ it worked.**
- **Not ordered yet.** We ran out of budget.
- One board means far fewer loose wires, which is our fix for the wiring problem.

<p align="center"><img src="../assets/photos/18-kicad-on-laptop.jpg" width="35%" alt="KiCad on laptop"> <img src="../assets/photos/17-phantom-v1-fc-render.jpg" width="35%" alt="Board render"></p>

---

## Part 6: FPV camera and local processing

- We built our own software system, **Mercury OS**.
- Later we added an **FPV camera** that **sends data** to the ground.
- **My laptop processes it locally.** Nothing has to go to the cloud.

📷 *Camera photo and a screen recording of the laptop processing the feed still to add.*

---

## Part 7: Real people testing the working core (Milestone 3)

| Tester | What they said | What we are doing about it |
|---|---|---|
| **Atheeq** (teammate) | The plane is a bit heavy. | Cutting weight. Battery still being checked *(to confirm: the Dolphin uses 6S, WAM-1 was planned on 4S)*. |
| **My dad** | All the systems work and show data, but the wiring could come loose in flight. | The Phantom V-1 FC board (Part 5). |
| **A mentor** | Same: systems work, wiring is a risk in flight. | Same fix. |

---

## Part 8: WAM-1, our own printed plane

We won a raffle with Creality and got an enclosed **Creality K2 Plus** 3D printer. With PLA we started printing our own plane: **WAM-1**.

<p align="center">
  <img src="../assets/photos/20-k2plus-printing-tail.jpg" width="32%" alt="X-tail printed in the K2 Plus">
  <img src="../assets/photos/21-printed-fin-with-servo.jpg" width="32%" alt="Printed fin with a servo">
  <img src="../assets/photos/22-wam1-tube-and-servo-mount.jpg" width="32%" alt="WAM-1 tube and servo mount">
  <br><em>The X-tail in the printer, a printed fin with its servo, and the WAM-1 tube with a servo mount.</em>
</p>

- **About a quarter is printed.** Tail hub and one fin done; two fin prints failed, cause still being worked out.
- **Not flown.** The centre of gravity is too far back as drawn. We fix that first.
- We also printed thrust-vectoring test parts on the K2 Plus ([video](../assets/videos/10-k2plus-printing-tvc-part.mp4)).

Build details: [logbook](../LOGBOOK.md) and [`docs/WAM1.md`](WAM1.md).

---

## What all this testing taught us
1. **Test in real air early.** A borrowed plane gave us 4 real flights before we had our own.
2. **Change one thing each flight.** SD card first, then live telemetry, then more sensors.
3. **Wiring is the weak point.** Vibration, unplugged sensors and our testers all said the same thing.
4. **Simulate before you risk hardware.** Gazebo and INAV let us test without crashing anything.
5. **Running out of money is part of it.** The board is designed and tested on the computer, and waits for budget.

## Still to confirm
- [ ] Which sensors were added for flights 3 and 4
- [ ] Labels on the indoor ground control screen (is 483 the SCD40 CO₂ in ppm?)
- [ ] 1 hour / 220 km/h / vertical take-off: goals, or reached in Gazebo?
- [ ] Battery for WAM-1: 4S or 6S
- [ ] The name of the second white airframe in photo 06
- [ ] Dates for each test
- [ ] Which flight and date the outdoor charts come from
- [ ] Which CO₂ sensor and units were used on the outdoor flight
