"""Radio/serial bridge: Teensy telemetry JSON lines -> Mercury server POST.

The flight controller prints one JSON object per line over USB serial, e.g.
    {"ts":1734600000,"temp_c":27.1,"co2_ppm":455,"pm2_5":16,...}

This bridge reads that serial port and POSTs each line to the Mercury server.
Requires pyserial only for real hardware (pip install pyserial).

Usage:
    python serial_bridge.py --port COM5 --baud 115200 --url http://127.0.0.1:8765
    python serial_bridge.py --replay session.jsonl --url http://127.0.0.1:8765
"""
from __future__ import annotations

import argparse
import json
import time
import urllib.request
from pathlib import Path


def post_frame(url: str, frame: dict, timeout: float = 2.0) -> bool:
    data = json.dumps(frame).encode("utf-8")
    req = urllib.request.Request(url.rstrip("/") + "/api/telemetry", data=data,
                                 headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return 200 <= resp.status < 300
    except OSError:
        return False


def main() -> None:
    ap = argparse.ArgumentParser(description="Telemetry serial/JSONL bridge to Mercury")
    ap.add_argument("--url", default="http://127.0.0.1:8765")
    ap.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--replay", help="JSON lines file to replay")
    ap.add_argument("--rate", type=float, default=5.0, help="replay rate (lines/s)")
    args = ap.parse_args()

    if args.replay:
        lines = Path(args.replay).read_text(encoding="utf-8").splitlines()
        sent = 0
        for line in lines:
            line = line.strip()
            if not line:
                continue
            try:
                frame = json.loads(line)
            except json.JSONDecodeError:
                continue
            frame.setdefault("source", "replay")
            if post_frame(args.url, frame):
                sent += 1
            time.sleep(1.0 / args.rate)
        print(f"replayed {sent}/{len(lines)} frames to {args.url}")
        return

    if not args.port:
        ap.error("give --port or --replay")
    import serial  # pyserial, only needed for live hardware

    with serial.Serial(args.port, args.baud, timeout=1) as ser:
        print(f"reading {args.port} @ {args.baud} -> {args.url}")
        while True:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue
            try:
                frame = json.loads(raw)
            except json.JSONDecodeError:
                continue
            frame.setdefault("source", "serial")
            post_frame(args.url, frame)


if __name__ == "__main__":
    main()
