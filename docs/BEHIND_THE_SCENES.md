# 🎬 Behind the Scenes of WAM-1

*How a pencil sketch in my notebook turned into a plane we are printing ourselves.*

Team Project Phantom · Rithish Dharanidharan (leader) · Atheeq Ahmmed · Haneen

> This is our story, told the way it happened. Most of it happened in a burst of about four days in December, and some steps came a few days before that. The test results and numbers are in the [testing report](TESTING_REPORT.md). The day-by-day build is in the [logbook](../LOGBOOK.md).

---

## 1. It started with a sketch ✏️

Before any wires, before any printer, there was a notebook.

<p align="center">
  <img src="../assets/photos/01-notebook-sketch.jpg" width="45%" alt="The first rough sketch of WAM-1">
  <br><em>The very first rough sketch. X-tail, a teardrop body, a NACA 4412 wing, and a shorter wing span. Top view and front view.</em>
</p>

It was just a rough drawing. But every big part of WAM-1 that we are printing today, the X-tail and the teardrop body, is already in it.

## 2. We had no plane, so we borrowed one ✈️

We had sensors and code, but no aircraft. A pilot here in the UAE trusted us with his plane, a green and white Volantex Ranger. We packed our electronics into it, taped our sensor box on top of the wing, and handed it back to him to fly.

<p align="center">
  <img src="../assets/photos/03-borrowed-plane-on-runway.jpg" width="40%" alt="The borrowed plane on the runway">
  <img src="../assets/photos/02-borrowed-plane-with-sensors.jpg" width="40%" alt="Our system on the borrowed plane">
</p>

Then it took off.

Watching something you built go up into the sky for the first time is a feeling we will not forget. For months it had only been code on a laptop and wires on a desk. Now it was flying. And when it came down, the data was there.

It flew **four times**. Every flight, we got all the data back. Every flight, we changed something:
- **First flight:** the data was saved on an SD card. We could only read it after landing.
- **Next flights:** we built our own **NRF telemetry** system so the data came down live.
- **Flights 3 and 4:** more sensors, and live telemetry, proven in the air.

## 3. We needed our own plane 🛩️

Borrowing is great, but you can't keep borrowing someone's plane forever. So we got our own: an **AtomRC Dolphin**, a forward-swept wing airframe from China with a lot of room inside for sensors. We soldered in an **AtomRC F405** flight controller and an Arduino, and set it up slowly, one step at a time.

<p align="center">
  <img src="../assets/photos/05-dolphin-at-the-field.jpg" width="30%" alt="The Dolphin at the field">
  <img src="../assets/photos/10-dolphin-bay-wiring.jpg" width="40%" alt="Late-night soldering">
  <br><em>The Dolphin at the field, and a late night of soldering under the magnifier lamp.</em>
</p>

<p align="center">
  <img src="../assets/photos/12-workbench.jpg" width="40%" alt="The workbench">
  <img src="../assets/photos/13-breadboard-oled.jpg" width="30%" alt="Breadboard test with a small screen">
  <br><em>Our desk most nights: wires everywhere, notebook open. Right: an early breadboard test with a small OLED screen.</em>
</p>

We built a **digital twin** of it in **Gazebo** running **INAV**, so we could test on the computer first. We dreamed big: an hour of autonomous flight, high speed, vertical take-off and belly landing. Those are still goals, not results.

It was a full system with our own custom telemetry. We also built our own dashboard, **Mercury**, to watch the sensor readings live on a laptop.

<p align="center">
  <a href="../assets/videos/03-dolphin-systems-on.mp4"><img src="../assets/videos/03-dolphin-systems-on.jpg" width="45%" alt="Video: the Dolphin powered up"></a>
  <a href="../assets/videos/01-mercury-dashboard-sensor-test.mp4"><img src="../assets/videos/01-mercury-dashboard-sensor-test.jpg" width="45%" alt="Video: Mercury dashboard"></a>
  <br><em>▶ The Dolphin powered up at night, and the Mercury dashboard showing live readings.</em>
</p>

## 4. Then things went wrong 😬

On the ground, the plane shook with **constant vibration**, and **sensors kept coming unplugged**. A plane that loses its sensors is just a plane. We needed something better than a nest of jumper wires.

## 5. So we designed our own flight controller 🧠

We opened KiCad and drew our own board from scratch: the **Phantom V-1 FC**. It grew from an **Arduino Uno**, to an **Arduino R4**, to a **Teensy 4.1**. We tested it on the computer and it worked.

<p align="center">
  <img src="../assets/photos/16-phantom-v1-fc-3d.jpg" width="60%" alt="Phantom V-1 FC">
</p>

Then we hit a wall every student team knows: **we ran out of budget.** The board is ready, but it is still waiting to be ordered.

## 6. A lucky break 🍀

Then something we did not expect: we **won a raffle with Creality**. The prize was an enclosed 3D printer, a **Creality K2 Plus**. For a team that had been borrowing planes and buying parts one at a time, this changed everything. Now we could make our own plane.

<p align="center">
  <a href="../assets/videos/10-k2plus-printing-tvc-part.mp4"><img src="../assets/videos/10-k2plus-printing-tvc-part.jpg" width="25%" alt="Video: the K2 Plus printing"></a>
  <img src="../assets/photos/23-tvc-print-1.jpg" width="30%" alt="Printed thrust vectoring part">
  <img src="../assets/photos/24-tvc-print-2.jpg" width="30%" alt="Printed thrust vectoring parts">
  <br><em>The K2 Plus at work, and some of our first prints: thrust-vectoring test parts.</em>
</p>

## 7. WAM-1 is being born 🖨️

With PLA in the printer, we started on our own custom plane: **WAM-1**, White Angel Mark-1. The same X-tail from the notebook sketch is now real plastic.

<p align="center">
  <img src="../assets/photos/20-k2plus-printing-tail.jpg" width="30%" alt="The X-tail in the printer">
  <img src="../assets/photos/21-printed-fin-with-servo.jpg" width="30%" alt="A printed fin with its servo">
  <img src="../assets/photos/22-wam1-tube-and-servo-mount.jpg" width="30%" alt="WAM-1 printed parts">
</p>

**About a quarter of it is printed.** Some prints failed. We are learning from each one and writing it down.

We also showed our work to people at an exhibition table, with our sensor boards, a 3D model of our future UAV, and a thrust-vectoring model.

<p align="center"><img src="../assets/photos/25-expo-table.jpg" width="40%" alt="Our exhibition table"></p>

## 8. Our own software, and eyes in the sky 👁️

Alongside the hardware, we built our **own custom operating system** for the plane, **Mercury OS**. Later we upgraded it with an **FPV camera** that sends its data down to the ground, where **my computer processes it locally**. No cloud, no internet needed.

We also ordered another **custom RC airframe from China** *(model to confirm)*, so we have more than one platform to test on.

<p align="center">
  <img src="../assets/photos/06-dolphin-and-second-airframe.jpg" width="45%" alt="The Dolphin next to our second airframe">
  <a href="../assets/videos/05-dolphin-and-ground-station.mp4"><img src="../assets/videos/05-dolphin-and-ground-station.jpg" width="45%" alt="Video: the Dolphin next to the laptop ground station"></a>
  <br><em>Our airframes side by side, and ▶ the Dolphin next to the laptop that receives and processes the data.</em>
</p>

## 9. People started to notice 🏆

We were **selected to showcase Project Phantom at GITEX YouthX** at Expo City Dubai. For a team that started with a sketch and a borrowed plane, that meant a lot.

## 10. Where we are now 📍

- Our system has **flown 4 times** on a borrowed plane and brought back data every time.
- We have our own Dolphin airframe, set up but **not flown yet**.
- We designed our own flight controller. It is waiting for budget.
- Our own software and FPV camera feed are processed locally on my computer.
- We have built **8 prototypes**: 4 have flown, 2 are waiting for permission to fly, and 2 are still being built.
- WAM-1, our newest, is **a quarter printed** and **has not flown yet**.

From a sketch in a notebook to a plane coming off our own printer. We are not done. But we are a lot further than a sketch.

*Thanks to the pilot who lent us his plane, to my dad and our mentor for testing, and to Creality for the printer.*
