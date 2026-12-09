# WAM-1 flight feasibility + rear-assembly fit check (2026-11-29)

## Verdict
- Wing makes enough lift; motor has enough thrust; turning and control power are fine.
- AS DRAWN THE CG IS ~100 mm TOO FAR AFT (static margin ~ -47 % MAC) -> not flyable. Must fix before flying.

## Wing / performance (S 0.150 m2, b 0.996 m, AR 6.6, CLmax(3D) ~1.07)
| AUW | wing loading | stall | 1.3 Vs | Vmax | best climb |
| 1.25 kg | 83 g/dm2 | 41 km/h | 53 km/h | 69 km/h | 4.1 m/s |
| 1.37 kg | 91 g/dm2 | 43 km/h | 56 km/h | 68 km/h | 3.5 m/s |
| 1.60 kg | 106 g/dm2 | 46 km/h | 60 km/h | 68 km/h | 2.6 m/s |
Thrust model: 9.3 N static (+-25 %), zero-thrust ~22 m/s. CD0 ~0.046 estimated.
Turns (1.37 kg, 16 m/s): 30 deg R45 m, 45 deg R26 m; 60 deg stalls. Keep >15 m/s in turns, bank <=45 deg.

## Control (4 flaps +-21 deg)
pitch dCm +-0.21 (need ~0.07), yaw dCn +-0.033, Cn_beta ~0.11/rad. Roll rate 190-400 deg/s (flaperon geometry ASSUMED).

## CG problem and fixes
Neutral point ~ y -470 mm (33 % MAC). CG ~ -543..-556 mm. Options (tail arm shrink included):
- wing aft ~140 mm (fins 212 g) -> SM +9 %, AUW 1.37 kg
- wing aft ~100 mm AND fins ~27 g each (108 g total) -> SM +9.5 %, AUW 1.27 kg
- nose ballast 330-660 g -> NOT recommended (1.6-2.0 kg)
Wing work is PARKED; focus is the rear assembly.

## Rear assembly fit (v29 files, computer check only - nothing printed)
- fin-hub gap 0.11-0.12 mm; key-fin 0.10; key-hub 0.40; flap-fin 0.30; no overlaps
- flap sweep +-30 deg servo (+-21 deg flap): no contact with own fin, other fins/flaps, hub; nearest other part >= 26.8 mm
- fin parts behind hub end >= 46 mm radius (motor bell r 13.75): clear
- fin-to-fin closest ~1.1 mm (UR/LR, UL/LL) near hub
- flap TE at y -950: prop disc must be behind it (~20 mm margin assumed); verify with real motor mount
- NOT re-checked: hub front joint to Fus4 (coordinate frames unverified) - test-fit printed hub
- each fin+flap 53-64 g; fin ~120 x 135 x 14 mm, flap ~72 x 40 mm: fits K2 Plus bed

## Open items
hinge test coupon; lightweight fins (~27 g each); flush window cover; strength re-check of larger servo window; slicer will auto-heal ~70-140 pinch edges per fin STL; nothing sliced/printed for flight.
