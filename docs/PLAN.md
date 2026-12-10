# Plan

Build phase: 1 to 19 Dec 2026. Demo day for Track 1 (Environment): 27 Dec, in person in Liwa, if selected.

Goal: a WAM-1 prototype that is as complete and as close to flying as we can honestly make it, a faster build loop, and a small offline local-AI demo, with everything we learn written down.

## How we work
- **Weekly tasks.** Each week we set a few concrete tasks, do them, then update `LOGBOOK.md` and `GOALS.md`.
- **Goals can change.** When a print fails or a test teaches us something, we change the goal and write down what changed and why. Failure is part of the record, not something to hide.
- **Only measured claims.** We report what we have printed, weighed, tested or run, and label everything else as planned.

## Week of 10 to 14 Dec
1. Find the cause of the failed fin prints; change one thing at a time; reprint.
2. Print the remaining fins and as much of the rear fuselage as we can, in short jobs.
3. Weigh every part and run `analysis/cg_calc.py`; move the wing aft until the centre of gravity works on paper.
4. Improve our earlier prototypes with what WAM-1 has taught us (print settings, fits, repair-friendly parts).
5. Design and print a 3D thrust vector mount, and run a simple flight simulation to test the idea before anything flies.

## Week of 15 to 19 Dec
1. Assemble the tail and as much of WAM-1 as is printed.
2. Ground tests on video: motor and prop, servo throws, range check, FPV link.
3. Local AI demo on recorded coastal and mangrove footage, running offline on our own computer: detect something, tag its position, produce a short alert, keep the raw video local. Measure how fast it runs and make it lighter.
4. Final write-up with a clear table of built, tested and planned.

## Faster build loop (runs through both weeks)
- Script the fin build and fit checks so a change takes minutes, not an evening.
- Short print jobs, one part at a time, tested before the next is printed.
- Keep the logbook current so a failed print becomes a lesson the same day.

## Only if every earlier check passes
A first flight, flown by a qualified pilot, with the required UAE authorisations. If a check fails, we fix it and do not fly.

## Definition of done
- Everything we claim is something we measured, and we say how.
- The logbook shows the real path, failures included.
- At least one measured result from our own hardware or our own offline AI demo.
