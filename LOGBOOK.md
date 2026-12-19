# 📓 WAM-1 Logbook

*The honest build diary of White Angel Mark-1: a small 3D-printed X-tail pusher plane, built by two students in the UAE.*

Team Project Phantom · Rithish Dharanidharan (leader) · Atheeq Ahmmed · Haneen
Tatweer Hackathon, Edition 2 · Track 1: Environment

> **Our one rule:** we only write down what we have actually done or tested. Failed prints stay in. If we don't know something yet, we say so.

---

## ⚡ Where we are right now

| Part | Status |
|---|---|
| Our system in the air | ✅ Flew 4 times on a borrowed Volantex Ranger. Data back every flight. See the [testing report](docs/TESTING_REPORT.md). |
| AtomRC Dolphin (our own airframe) | 🟡 Set up with F405 + INAV. Ground tests showed vibration and loose sensors. Not flown. |
| Our own flight controller (Phantom V-1 FC) | 🟡 Designed in KiCad, tested on the computer. Not ordered yet (budget). |
| Earlier prototype | ✅ Rebuilt and ready to tinker with. Our test bed for new ideas. |
| WAM-1 airframe | 🟡 About a quarter printed. |
| Tail hub | ✅ Printed |
| Fins (v34) | 🟡 One printed, two prints failed. Cause still being worked out. |
| Systems | ✅ Testers saw them work and show data. |
| Wiring | 🔴 Could come loose in flight. A PCB is designed and in a load test on the computer. |
| Weight | 🔴 Too heavy for now. Working on cutting it. |
| Centre of gravity | 🔴 Too far back as drawn. The wing needs to move aft. |
| Prototypes | 8 built: 4 flown, 2 waiting for flight permission, 2 being built. |
| WAM-1 flight | ⛔ WAM-1, our newest prototype, has not flown yet. |

## 🧪 Who tested it (Milestone 3)

| Tester | What they said | What we are doing about it |
|---|---|---|
| **Atheeq** (teammate) | The plane is a bit heavy. | Cutting weight. We plan to use a 6S battery, which we think can handle it, but we have not tested that yet. |
| **My dad** | All the systems work and show data, but the wiring could come loose during flight. | Designed a PCB to replace the loose wiring. Testing the load on the computer first, then getting it made and testing it for real. |
| **A mentor** | Same as above: systems work, wiring is a risk in flight. | Same fix: the PCB. |

**The big lesson:** fresh eyes found a problem we had stopped seeing. The wiring is now near the top of our list.

---

## 🗓️ The diary

### Before WAM-1: how we got here (in my own words)
Most of this happened in a burst of about four days in December, with some steps a few days before that. Photos and videos are in the [testing report](docs/TESTING_REPORT.md) and [behind the scenes](docs/BEHIND_THE_SCENES.md).

<p align="center">
  <img src="assets/photos/01-notebook-sketch.jpg" width="24%" alt="Notebook sketch">
  <img src="assets/photos/03-borrowed-plane-on-runway.jpg" width="24%" alt="Borrowed plane">
  <img src="assets/photos/05-dolphin-at-the-field.jpg" width="24%" alt="AtomRC Dolphin">
  <img src="assets/photos/20-k2plus-printing-tail.jpg" width="24%" alt="WAM-1 tail in the K2 Plus">
  <br><em>Sketch → borrowed plane → our own Dolphin → WAM-1 coming off our own printer.</em>
</p>

- **It started as a small sketch** in my notebook.
- **We borrowed a plane** from a pilot in the UAE, added our system, and flew it for the first time. Seeing our system in the air was a big moment for us.
- **It flew 4 flights**, about 28 minutes of flight data in total. We got all the data every flight, and every flight something was improved.
- **Flight 1:** data stored on an SD card. **Then:** our own NRF telemetry system. **Flights 3 and 4:** proved it with more sensors.
- **We needed our own plane**, so we got a custom model imported from China (AtomRC Dolphin) and soldered in an AtomRC F405. Its forward-swept wing has huge space for sensors. We set it up slowly.
- **Digital testing and a digital twin** in Gazebo with INAV. Goals for it: autonomous flight for about an hour, speed up to 220 km/h, vertical take-off and belly landing *(goals, not flown)*. A full system with our own custom telemetry.
- **Problems:** constant vibration and sensors coming unplugged during ground testing.
- **So we made our own flight controller** in KiCad, a whole custom board with everything on it. Upgraded from Arduino Uno to Arduino R4, then to Teensy 4.1. Digitally tested, and it worked. We have to order it, but we ran out of budget.
- **Lucky break:** we won a raffle with Creality and got an enclosed 3D printer, a Creality K2 Plus. With PLA we started making our own custom plane, WAM-1. About a quarter is done.
- **We also ordered** another custom RC airframe from China *(model to confirm)*.
- **We built our own custom OS, Mercury OS**, later upgraded with an FPV camera that transmits data, and my computer processes it locally.

### Sat 28 Nov: the base
Set up the WAM-1 airframe in FreeCAD. Decisions that day: pusher, X-tail, A2212 motor, 4S battery, analog FPV, PLA, no landing gear, no flaps, no carbon rods for version one. We named it White Angel Mark-1.

### Sun 29 Nov: first reality check
Ran a flight feasibility check on the design. The good news: the wing and motor look big enough. The bad news: **as drawn, the centre of gravity is far too far back.** The plane would not be flyable. The likely fix is to move the wing aft and/or make the fins lighter. We parked the wing and decided to finish the back of the plane first.

Also decided: no servo hidden inside the fin. A servo standing in the fin with an outside pushrod is easier to repair. That is the point of the whole project, so repairability won.

### Mon 30 Nov: fins, fins, fins
Fin design went through version after version: smoother surfaces, a flap that prints in place so nobody has to assemble a hinge, a separate control horn we can add later. We drew v29 and kept its flap and hinge idea. Then we tried a two-piece fin (v31). **We abandoned it.**

### Tue 1 Dec: simpler is better
v32 made the fin one piece. v33 gave it a flat root with no saddle. v34, the same evening, raised the roof over the key channel by 0.2 mm. On the computer, all four fins fit the hub with no overlaps and a small clearance.

Our own note on this: the gaps are tight for PLA and some walls are thin. We will not know until it is printed.

### Wed 2 Dec: writing it all down
Wrote the build index ([`docs/BUILD_INDEX.md`](docs/BUILD_INDEX.md)) so the whole project can be rebuilt on another machine.

### Between 2 and 9 Dec: first prints
Printed the **tail hub**. Printed **one fin**. Two other fin prints **failed**. We are still working out why, and what to change before the next try. (We will add the cause here when we know it.)

### Wed 9 Dec: where we stood
Hub and one fin in hand, two failed prints on the bench, the wing still to be moved aft, nothing flown. We joined this hackathon to build a real thing and learn in public. This is what that looked like on day nine.

### Thu 17 Dec: writing down everything we tested before WAM-1
We finally wrote up all the testing that came before WAM-1, with photos and videos. Full details in the [testing report](docs/TESTING_REPORT.md), and the story in [behind the scenes](docs/BEHIND_THE_SCENES.md).

- **Borrowed plane:** our system flew 4 times on a Volantex Ranger lent to us by a pilot. Flights 1 and 2 saved data to an SD card (6 to 7 minutes each, up to 150 m). Flights 3 and 4 used our NRF live telemetry with more sensors. We got the data every flight and improved something each time.
- **AtomRC Dolphin:** our own airframe, with an AtomRC F405 NAVI and INAV. Ground tests showed constant vibration and sensors coming unplugged. Not flown.
- **Digital twin:** built in Gazebo with INAV.
- **Our own flight controller:** Phantom V-1 FC in KiCad, from Arduino Uno to R4 to Teensy 4.1. Works on the computer. Not ordered yet, we ran out of budget.
- **Indoor ground test readings** from our Mercury dashboard videos (separate from the outdoor flights): 25.9 °C, 39 % humidity, PM2.5 16, PM10 27, raw gas 778 to 797. Second session: 26.7 to 26.8 °C, 58 %, raw gas 786.
- **Printer:** we won a Creality K2 Plus in a raffle. That is what WAM-1 is printed on.

- **Outdoor flight charts** from our ground control station are in the report. The numbers we give are approximate, read off the charts.

Still to confirm: total flight time, which sensors were added on flights 3 and 4, and dates for each test.

### Tue 15 Dec: who tested it, and what they told us
Our earlier prototype is rebuilt and ready to tinker with again. About a quarter of WAM-1 is now printed. Nothing has flown.

People outside our own heads have tried our working core. Atheeq said the plane is a bit heavy. My dad and a mentor said all the systems work and show data, but the wiring could come loose during flight. Full details are in the table above. Our answer to the wiring problem is a PCB, which is now in a load test on the computer.

### Sat 19 Dec: final submission day
- Added the video of our **first flight with our sensor payload** (PM2.5, gas, MPU-6050, GPS, DHT, BME680) on the borrowed plane.
- Added our software in `phantom_software/`: a rebuilt Mercury ground station with alerts (runs on sample data for now), an offline AI detector (pre-trained, finds boats and people, not oil), and the Phantom V-1 flight controller firmware (control math tested on a PC, not compiled yet).
- Built a **tail-sitter VTOL version of WAM-1 in Gazebo** (`vtol_sim/`). It takes off, flies a mission and lands on its tail **in simulation only**. The pitch-up back to hover is still rough and needs tuning.
- Wrote [JUDGES.md](JUDGES.md), with a clear list of what is real and what is simulated.
- WAM-1 itself is still being printed and has not flown.

---

## 💡 What we have learned so far
- A hinge that prints in place saves hours of assembly, but it needs patience to tune.
- Designing on a computer and printing are two different skills. The computer said the fit was good. The printer gets the final vote.
- Every wasted print is information, if we write down what went wrong.
- Show it to other people early. Testers spotted the loose-wiring risk, not us.

## 🔜 Next entries
- [ ] Cause of the two failed fin prints, and the fix
- [ ] PCB load test result, then the real board on the bench
- [ ] Weight cuts, and a real test on the 6S battery
- [ ] First weigh-in of every part, then the CG calculation
- [ ] Ground tests

## 📁 Files behind this logbook
- Testing report: [`docs/TESTING_REPORT.md`](docs/TESTING_REPORT.md)
- Behind the scenes: [`docs/BEHIND_THE_SCENES.md`](docs/BEHIND_THE_SCENES.md)
- Photos and videos: [`assets/`](assets/)
- Tail hub: [`cad/tail_hub/`](cad/tail_hub/)
- Final v34 fins and print-in-place flaps: [`cad/v34_final_fins/`](cad/v34_final_fins/)
- Flap motion check: [`docs/flap_motion_proof.png`](docs/flap_motion_proof.png)
- Our plan: [`docs/PLAN.md`](docs/PLAN.md)
