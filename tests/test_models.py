import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "analysis"))

import cg_calc  # noqa: E402


def test_cg_two_equal_masses_sits_in_the_middle():
    rows = [{"mass_g": "100", "x_mm": "0"}, {"mass_g": "100", "x_mm": "200"}]
    cg, mass = cg_calc.cg_mm(rows)
    assert cg == 100 and mass == 200


def test_cg_moves_toward_the_heavier_part():
    rows = [{"mass_g": "300", "x_mm": "0"}, {"mass_g": "100", "x_mm": "400"}]
    cg, _ = cg_calc.cg_mm(rows)
    assert cg == 100
