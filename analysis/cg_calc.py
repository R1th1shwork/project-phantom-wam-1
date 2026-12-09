"""Centre-of-gravity and static-margin check for WAM-1 (fill in real weights).

Usage:  python analysis/cg_calc.py analysis/wam1_components.csv --mac-le 120 --mac 190 --np 0.30

x_mm is measured from the nose datum, positive aft. Weigh every part on a scale
and measure its x position; do not guess. --mac-le is the x of the wing mean
aerodynamic chord leading edge, --mac its length, --np the neutral point as a
fraction of MAC (from a tool such as XFLR5/AVL or the designer's data).
A static margin of about +5% to +15% MAC is the usual target for a first flight.
"""
import argparse
import csv


def cg_mm(rows):
    mass = sum(float(r["mass_g"]) for r in rows)
    return sum(float(r["mass_g"]) * float(r["x_mm"]) for r in rows) / mass, mass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--mac-le", type=float, required=True)
    ap.add_argument("--mac", type=float, required=True)
    ap.add_argument("--np", type=float, required=True, help="neutral point, fraction of MAC")
    a = ap.parse_args()
    rows = list(csv.DictReader(open(a.csv)))
    cg, mass = cg_mm(rows)
    cg_pct = (cg - a.mac_le) / a.mac
    sm = a.np - cg_pct
    print(f"mass {mass:.0f} g | CG at x={cg:.1f} mm = {cg_pct*100:.1f}% MAC | static margin {sm*100:+.1f}% MAC")
    shift = (0.10 - sm) * a.mac  # positive: CG must move forward
    if shift > 0:
        print(f"to reach +10% MAC static margin: move CG forward by {shift:.0f} mm")
    else:
        print(f"CG is {-shift:.0f} mm further forward than the +10% MAC point")


if __name__ == "__main__":
    main()
