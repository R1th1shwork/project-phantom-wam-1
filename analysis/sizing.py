"""Energy, endurance and reach model for the Phantom Sentinel concept aircraft.

Everything here is a *model*, not a measurement. Every input lives in the
`Config` dataclass so it can be challenged, changed and re-run.

Run:  python analysis/sizing.py            (prints a table, writes results/)
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, asdict, replace
from pathlib import Path

G = 9.81


@dataclass(frozen=True)
class Config:
    # --- airframe (concept, not built) ---
    mass_kg: float = 4.0            # MTOW incl. VTOL hardware, battery, payload
    wing_area_m2: float = 0.65      # span ~2.4 m, mean chord ~0.27 m
    ld_cruise: float = 14.0         # conservative for a small UAV with fuselage + X-tail
    cruise_ms: float = 16.0         # m/s (~58 km/h)
    # --- propulsion ---
    eta_prop: float = 0.60          # battery -> thrust (ESC * motor * prop)
    # --- hotel loads (always on) ---
    avionics_w: float = 5.0         # flight controller, GPS, telemetry radio
    camera_w: float = 5.0           # payload camera + gimbal
    edge_ai_w: float = 10.0         # Jetson-class module in a low-power mode
    # --- battery ---
    battery_wh: float = 300.0       # ~1.2 kg of Li-ion at ~250 Wh/kg pack level
    usable_frac: float = 0.80       # keep 20% reserve
    # --- solar ---
    cell_cover_frac: float = 0.60   # fraction of wing area covered with cells
    cell_eff: float = 0.20          # encapsulated cell efficiency (not the 24%+ datasheet)
    mppt_eff: float = 0.95
    thermal_derate: float = 0.92    # hot wing surface in UAE sun
    clearness: float = 0.80         # dust / haze factor on clear-sky irradiance
    # --- VTOL ---
    rotors: int = 4
    rotor_diam_m: float = 0.305     # 12 in
    figure_of_merit: float = 0.60
    hover_s_takeoff: float = 60.0
    hover_s_landing: float = 75.0
    # --- site ---
    lat_deg: float = 24.1           # Al Mirfa / Sir Bani Yas area
    day_of_year: int = 343          # 9 Dec
    air_density: float = 1.15       # warm air, kg/m3


# ---------------------------------------------------------------- power model
def cruise_electrical_w(c: Config) -> float:
    aero_w = c.mass_kg * G * c.cruise_ms / c.ld_cruise
    return aero_w / c.eta_prop


def hotel_w(c: Config) -> float:
    return c.avionics_w + c.camera_w + c.edge_ai_w


def hover_electrical_w(c: Config) -> float:
    thrust = c.mass_kg * G
    disk = c.rotors * math.pi * (c.rotor_diam_m / 2) ** 2
    ideal = thrust ** 1.5 / math.sqrt(2 * c.air_density * disk)
    return ideal / c.figure_of_merit


def vtol_overhead_wh(c: Config) -> float:
    return hover_electrical_w(c) * (c.hover_s_takeoff + c.hover_s_landing) / 3600


# ---------------------------------------------------------------- solar model
def declination_rad(day: int) -> float:
    return math.radians(-23.44) * math.cos(2 * math.pi / 365 * (day + 10))


def ghi_w_m2(c: Config, hour: float) -> float:
    """Haurwitz clear-sky global horizontal irradiance, scaled by clearness."""
    lat, dec = math.radians(c.lat_deg), declination_rad(c.day_of_year)
    ha = math.radians(15 * (hour - 12))
    cosz = math.sin(lat) * math.sin(dec) + math.cos(lat) * math.cos(dec) * math.cos(ha)
    if cosz <= 0.02:
        return 0.0
    return c.clearness * 1098 * cosz * math.exp(-0.059 / cosz)


def solar_w(c: Config, hour: float) -> float:
    area = c.wing_area_m2 * c.cell_cover_frac
    return ghi_w_m2(c, hour) * area * c.cell_eff * c.mppt_eff * c.thermal_derate


def daily_solar_wh(c: Config, step_h: float = 1 / 60) -> float:
    return sum(solar_w(c, h * step_h) * step_h for h in range(int(24 / step_h)))


# ---------------------------------------------------------------- simulation
def simulate(c: Config, start_hour: float, dt_h: float = 1 / 60, max_h: float = 48.0) -> dict:
    """Fly level cruise from `start_hour` until usable battery is exhausted.

    Returns endurance and whether the aircraft could stay up indefinitely
    (battery never fell below the reserve line over 24 h).
    """
    load = cruise_electrical_w(c) + hotel_w(c)
    usable = c.battery_wh * c.usable_frac
    energy = max(usable - vtol_overhead_wh(c), 0.0)  # launch cost paid up front
    t, e = 0.0, energy
    while t < max_h:
        hour = (start_hour + t) % 24
        e += (solar_w(c, hour) - load) * dt_h
        e = min(e, usable)  # battery cannot exceed full
        if e <= 0:
            return {"endurance_h": round(t, 2), "indefinite": False}
        t += dt_h
    return {"endurance_h": max_h, "indefinite": True}


def best_start(c: Config) -> dict:
    best = max(
        ((s / 4, simulate(c, s / 4)) for s in range(0, 96)),
        key=lambda x: x[1]["endurance_h"],
    )
    return {"start_hour": best[0], **best[1]}


def reach_km(c: Config, reserve: float = 0.30) -> dict:
    """Battery-only radius of action (out and back), ignoring solar."""
    load = cruise_electrical_w(c) + hotel_w(c)
    usable = c.battery_wh * c.usable_frac - vtol_overhead_wh(c)
    hours = usable * (1 - reserve) / load
    total_km = hours * c.cruise_ms * 3.6
    return {"battery_only_hours_with_reserve": round(hours, 2),
            "radius_km": round(total_km / 2, 1)}


def run_all(c: Config) -> dict:
    return {
        "config": asdict(c),
        "cruise_electrical_w": round(cruise_electrical_w(c), 1),
        "hotel_w": hotel_w(c),
        "total_cruise_load_w": round(cruise_electrical_w(c) + hotel_w(c), 1),
        "hover_electrical_w": round(hover_electrical_w(c)),
        "vtol_overhead_wh": round(vtol_overhead_wh(c), 1),
        "solar_peak_w": round(max(solar_w(c, h / 10) for h in range(240)), 1),
        "solar_daily_wh": round(daily_solar_wh(c)),
        "endurance_no_solar_h": simulate(replace(c, cell_cover_frac=0.0), 9.0)["endurance_h"],
        "endurance_solar_from_0900": simulate(c, 9.0),
        "endurance_solar_best_start": best_start(c),
        "reach": reach_km(c),
    }


def scenarios() -> dict:
    base = Config()
    return {
        "dec_baseline": base,
        "jun_baseline": replace(base, day_of_year=172),
        "dec_dusty_day": replace(base, clearness=0.55),
        "dec_better_ld18": replace(base, ld_cruise=18.0),
        "dec_light_3kg": replace(base, mass_kg=3.0, battery_wh=220.0),
        "dec_no_edge_ai": replace(base, edge_ai_w=0.0),
        # What it would take to approach long endurance: bigger, slower, cleaner wing.
        "dec_long_endurance": replace(base, mass_kg=4.5, wing_area_m2=1.3, ld_cruise=22.0,
                                      cruise_ms=13.0, cell_cover_frac=0.70, battery_wh=450.0),
    }


def main() -> None:
    out = Path(__file__).resolve().parent.parent / "results"
    out.mkdir(exist_ok=True)
    results = {name: run_all(cfg) for name, cfg in scenarios().items()}
    (out / "sizing_results.json").write_text(json.dumps(results, indent=2))
    hdr = f"{'scenario':18} {'load W':>7} {'solar pk':>9} {'solar Wh/d':>10} {'no-solar h':>10} {'solar h (9am)':>14} {'best start h':>13} {'radius km':>10}"
    print(hdr)
    for name, r in results.items():
        s9 = r["endurance_solar_from_0900"]
        sb = r["endurance_solar_best_start"]
        f = lambda s: ">48 (indef.)" if s["indefinite"] else f"{s['endurance_h']:.1f}"
        print(f"{name:18} {r['total_cruise_load_w']:7.1f} {r['solar_peak_w']:9.1f} "
              f"{r['solar_daily_wh']:10d} {r['endurance_no_solar_h']:10.1f} {f(s9):>14} "
              f"{f(sb):>13} {r['reach']['radius_km']:10.1f}")


if __name__ == "__main__":
    main()
