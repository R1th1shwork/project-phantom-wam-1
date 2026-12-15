# WAM-1 logbook

An honest, dated record of the build. Facts come from our files and notes. Where we do not yet know something, we say so.

---

### Sat 28 Nov: the base
Started from the Eclipson Model A files and set up the WAM-1 airframe in FreeCAD. Decisions that day: pusher, X-tail, A2212 motor, 4S battery, analog FPV, PLA, no landing gear, no flaps, no carbon rods for version one. We named it White Angel Mark-1.

### Sun 29 Nov: first reality check
Ran a flight feasibility check on the design. The good news: the wing and motor look big enough. The bad news: **as drawn, the centre of gravity is far too far back.** The plane would not be flyable. The likely fix is to move the wing aft and/or make the fins lighter. We parked the wing and decided to finish the back of the plane first.
Also decided: no servo hidden inside the fin. A servo standing in the fin with an outside pushrod is easier to repair. That is the point of the whole project, so repairability won.

### Mon 30 Nov: fins, fins, fins
Fin design went through version after version: smoother surfaces, a flap that prints in place so nobody has to assemble a hinge, a separate control horn we can add later. We drew v29 and kept its flap and hinge idea. Then tried a two-piece fin (v31). **We abandoned it.**

### Tue 1 Dec: simpler is better
v32 made the fin one piece. v33 gave it a flat root with no saddle. v34, the same evening, raised the roof over the key channel by 0.2 mm. On the computer, all four fins fit the hub with no overlaps and a small clearance.
Our own note on this: the gaps are tight for PLA and some walls are thin. We will not know until it is printed.

### Wed 2 Dec: writing it all down
Wrote the build index so the whole project can be rebuilt on another machine.

### Between 2 and 9 Dec: first prints
Printed the **tail hub**. Printed **one fin**. Two other fin prints **failed**. We are still working out why, and what to change before the next try. (We will add the cause here when we know it.)

### Wed 9 Dec: where we stand
Hub and one fin in hand, two failed prints on the bench, the wing still to be moved aft, nothing flown. We joined this hackathon to build a real thing and learn in public. This is what that looks like on day nine.

### Tue 15 Dec: who tested it, and what they told us
Where the build is now: our earlier prototype is rebuilt and ready to tinker with again. We use it to try ideas before they go into WAM-1. About a quarter of WAM-1 is now printed. Nothing has flown.

People outside the screen have tried our working core. Here is what they said, and what we are doing about it:

- **Atheeq (teammate):** said the plane is a bit heavy. We are working on cutting weight. We plan to run it on a 6S battery, which we think can handle the current weight, but we have not tested that yet.
- **My dad and a mentor:** said all the systems work and show data. But they spotted a real problem: the wiring could come loose during flight. We have designed a PCB to replace the loose wiring and are testing the load on the computer first. If that works out, we will get it made and test it for real.

What we learned: people looking at it with fresh eyes found things we had stopped seeing. The wiring problem is now near the top of our list.

---

## What we have learned so far
- A hinge that prints in place saves hours of assembly, but it needs patience to tune.
- Designing it on a computer and printing it are two different skills. The computer said the fit was good. The printer gets the final vote.
- Every wasted print is information, if we write down what went wrong.
- Show it to other people early. A loose-wiring risk was spotted by testers, not by us.

## Next entries
- PCB load test result, then the printed board on the bench.
- Weight cuts, and a real test on the 6S battery.
- Cause of the two failed fin prints, and the fix.
- First weigh-in of every part, then the CG calculation.
- Ground tests.
