"""Plot endurance by scenario and the December solar/load curve -> assets/."""
import sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sizing as sz
from dataclasses import replace
sz.replace = replace

root = Path(__file__).resolve().parent.parent
(root / "assets").mkdir(exist_ok=True)
sc = sz.scenarios()
names = list(sc)
no_sun = [sz.simulate(sz.replace(c, cell_cover_frac=0.0), 9.0)["endurance_h"] for c in sc.values()]
sun = [sz.best_start(c)["endurance_h"] for c in sc.values()]

fig, ax = plt.subplots(figsize=(9, 4.6))
x = range(len(names))
ax.bar([i - 0.2 for i in x], no_sun, 0.4, label="battery only", color="#9aa5b1")
ax.bar([i + 0.2 for i in x], sun, 0.4, label="battery + wing solar (best start)", color="#1f7a5c")
ax.axhline(13, ls="--", color="#b3261e", lw=1)
ax.text(len(names) - 0.5, 13.2, "13 h (website claim)", ha="right", color="#b3261e", fontsize=8)
ax.set_xticks(list(x)); ax.set_xticklabels([n.replace("_", "\n") for n in names], fontsize=7)
ax.set_ylabel("modelled endurance (h)"); ax.set_title("Phantom Sentinel: modelled endurance (assumption-driven, see sizing.py)")
ax.legend(); fig.tight_layout(); fig.savefig(root / "assets" / "endurance_scenarios.png", dpi=150)

c = sz.Config(); load = sz.cruise_electrical_w(c) + sz.hotel_w(c)
hrs = [h / 10 for h in range(0, 240)]
fig, ax = plt.subplots(figsize=(8, 3.6))
ax.plot(hrs, [sz.solar_w(c, h) for h in hrs], color="#1f7a5c", label="solar output (W)")
ax.axhline(load, color="#b3261e", ls="--", label=f"cruise load {load:.0f} W")
ax.set_xlabel("hour of day (9 Dec, 24.1N)"); ax.set_ylabel("W"); ax.legend(); ax.set_title("Baseline 4 kg: solar never covers cruise load")
fig.tight_layout(); fig.savefig(root / "assets" / "solar_vs_load.png", dpi=150)
print("plots ok")
