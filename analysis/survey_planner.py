"""Camera footprint, survey time and response-time maths for Al Dhafra missions.

Run:  python analysis/survey_planner.py
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Camera:
    sensor_w_mm: float = 13.2      # 1-inch type sensor
    sensor_h_mm: float = 8.8
    focal_mm: float = 8.8
    px_w: int = 5472
    px_h: int = 3648


def gsd_m(cam: Camera, agl_m: float) -> float:
    """Ground sample distance (metres per pixel) across-track."""
    return cam.sensor_w_mm * agl_m / (cam.focal_mm * cam.px_w)


def swath_m(cam: Camera, agl_m: float) -> float:
    return gsd_m(cam, agl_m) * cam.px_w


def max_speed_for_blur(cam: Camera, agl_m: float, shutter_s: float, blur_px: float = 0.5) -> float:
    """Highest ground speed that keeps motion blur under `blur_px` pixels."""
    return blur_px * gsd_m(cam, agl_m) / shutter_s


def mapping_rate_km2_h(cam: Camera, agl_m: float, speed_ms: float, side_overlap: float = 0.70) -> float:
    line_spacing = swath_m(cam, agl_m) * (1 - side_overlap)
    return line_spacing * speed_ms * 3.6 / 1000


def coastline_hours(length_km: float, speed_ms: float) -> float:
    return length_km * 1000 / speed_ms / 3600


def response_minutes(distance_km: float, dash_ms: float, launch_s: float = 90) -> float:
    """Alarm -> eyes on target: VTOL launch + straight-line dash."""
    return launch_s / 60 + distance_km * 1000 / dash_ms / 60


def multirotor_radius_km(flight_min: float = 25, speed_ms: float = 10, reserve: float = 0.30) -> float:
    return flight_min * 60 * (1 - reserve) * speed_ms / 1000 / 2


def main() -> None:
    cam = Camera()
    rows = {}
    for agl in (60, 100, 120):
        rows[f"agl_{agl}m"] = {
            "gsd_cm": round(gsd_m(cam, agl) * 100, 2),
            "swath_m": round(swath_m(cam, agl)),
            "max_speed_ms_for_half_px_blur_at_1_1000s": round(max_speed_for_blur(cam, agl, 1 / 1000), 1),
            "mapping_km2_per_h_at_16ms_70pct_overlap": round(mapping_rate_km2_h(cam, agl, 16), 2),
        }
    rows["coastline_100km_at_16ms_h"] = round(coastline_hours(100, 16), 2)
    rows["response_min_20km_dash_20ms"] = round(response_minutes(20, 20), 1)
    rows["response_min_40km_dash_20ms"] = round(response_minutes(40, 20), 1)
    rows["multirotor_radius_km_25min"] = round(multirotor_radius_km(), 1)
    out = Path(__file__).resolve().parent.parent / "results"
    out.mkdir(exist_ok=True)
    (out / "survey_results.json").write_text(json.dumps(rows, indent=2))
    print(json.dumps(rows, indent=2))


if __name__ == "__main__":
    main()
