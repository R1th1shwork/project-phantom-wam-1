import math
import sys
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "analysis"))

import sizing as sz  # noqa: E402
import survey_planner as sp  # noqa: E402
import cg_calc  # noqa: E402,F401


def test_cruise_power_matches_hand_calc():
    c = sz.Config()
    # 4 kg * 9.81 * 16 m/s / 14 / 0.60 = 74.7 W
    assert math.isclose(sz.cruise_electrical_w(c), 74.7, abs_tol=0.1)


def test_hover_power_matches_actuator_disk_theory():
    c = sz.Config()
    disk = 4 * math.pi * (0.305 / 2) ** 2
    ideal = (4 * 9.81) ** 1.5 / math.sqrt(2 * 1.15 * disk)
    assert math.isclose(sz.hover_electrical_w(c), ideal / 0.6, rel_tol=1e-9)


def test_no_sun_at_night_and_sun_at_noon():
    c = sz.Config()
    assert sz.ghi_w_m2(c, 0.0) == 0.0
    assert sz.ghi_w_m2(c, 12.0) > 400


def test_solar_never_reduces_endurance():
    c = sz.Config()
    with_sun = sz.simulate(c, 9.0)["endurance_h"]
    no_sun = sz.simulate(replace(c, cell_cover_frac=0.0), 9.0)["endurance_h"]
    assert with_sun >= no_sun


def test_summer_beats_winter():
    c = sz.Config()
    assert sz.daily_solar_wh(replace(c, day_of_year=172)) > sz.daily_solar_wh(c)


def test_gsd_formula():
    cam = sp.Camera()
    # 13.2 mm * 120 m / (8.8 mm * 5472 px) = 0.0329 m/px
    assert math.isclose(sp.gsd_m(cam, 120), 0.0329, abs_tol=1e-4)


def test_swath_scales_with_altitude():
    cam = sp.Camera()
    assert math.isclose(sp.swath_m(cam, 120), 2 * sp.swath_m(cam, 60))


def test_response_time_is_monotonic_in_distance():
    assert sp.response_minutes(40, 20) > sp.response_minutes(20, 20)


def test_cg_calc_two_masses():
    import cg_calc
    rows = [{"mass_g": "100", "x_mm": "0"}, {"mass_g": "100", "x_mm": "200"}]
    cg, mass = cg_calc.cg_mm(rows)
    assert cg == 100 and mass == 200
