"""Mercury - Project Phantom ground station server (standard library + numpy-free).

Runs a small local web server for the Mercury dashboard:
  GET  /                    dashboard page
  GET  /static/*            dashboard files
  GET  /api/health          server status
  GET  /api/latest          newest telemetry frame
  GET  /api/history?n=300   last N frames
  GET  /api/alerts          alert list
  GET  /api/stream          live Server-Sent Events (SSE) stream
  POST /api/telemetry       push one telemetry frame (JSON) from a radio bridge

Telemetry sources:
  --source sim    built-in flight simulator (default, for demo and tests)
  --source idle   no simulator; frames arrive only through POST /api/telemetry

Run:
  python server.py --host 127.0.0.1 --port 8765 --source sim
"""
from __future__ import annotations

import argparse
import json
import math
import mimetypes
import queue
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parent
STATIC = ROOT / "static"

# Alert limits (tune against real sensor calibration).
LIMITS = {
    "co2_ppm": 1000.0,       # high CO2
    "pm2_5": 35.0,           # WHO 24 h guideline (ug/m3)
    "pm10": 50.0,
    "gas_raw": 650.0,        # MQ-135 raw falls below this = gas plume
    "temp_c": 45.0,
    "battery_v": 13.6,       # 4S low pack
    "link_timeout_s": 3.0,
}


def now_s() -> float:
    return time.time()


def validate_frame(frame: dict) -> dict:
    """Keep only known fields with numeric values and a timestamp."""
    numeric = {
        "lat", "lon", "alt_m", "speed_ms", "heading_deg", "temp_c", "humidity_pct",
        "pressure_hpa", "gas_raw", "pm1_0", "pm2_5", "pm10", "co2_ppm", "battery_v",
        "rssi_dbm", "sats",
    }
    out: dict = {"ts": float(frame.get("ts", now_s()))}
    for key in numeric:
        if key in frame and frame[key] is not None:
            try:
                out[key] = float(frame[key])
            except (TypeError, ValueError):
                pass
    out["source"] = str(frame.get("source", "external"))
    out["link_ok"] = bool(frame.get("link_ok", True))
    return out


def evaluate_alerts(frame: dict) -> list[dict]:
    """Return the alert keys that are active for one telemetry frame."""
    active: list[dict] = []
    checks = [
        ("co2_high", "CO2 high", frame.get("co2_ppm", 0) > LIMITS["co2_ppm"], "warning"),
        ("pm25_high", "PM2.5 high", frame.get("pm2_5", 0) > LIMITS["pm2_5"], "warning"),
        ("pm10_high", "PM10 high", frame.get("pm10", 0) > LIMITS["pm10"], "warning"),
        ("gas_plume", "Gas plume (MQ-135 drop)", frame.get("gas_raw", 9999) < LIMITS["gas_raw"], "critical"),
        ("temp_high", "Temperature high", frame.get("temp_c", 0) > LIMITS["temp_c"], "warning"),
        ("battery_low", "Battery low", 0 < frame.get("battery_v", 99) < LIMITS["battery_v"], "warning"),
    ]
    for key, text, hit, level in checks:
        if hit:
            active.append({"key": key, "text": text, "level": level})
    if not frame.get("link_ok", True):
        active.append({"key": "link_lost", "text": "Telemetry link lost", "level": "critical"})
    return active


class TelemetryState:
    """Thread-safe latest frame, history, and alert log."""

    def __init__(self, maxlen: int = 900):
        self.lock = threading.Lock()
        self.latest: dict | None = None
        self.history: deque[dict] = deque(maxlen=maxlen)
        self.alerts: deque[dict] = deque(maxlen=100)
        self.frame_count = 0
        self.last_rx = 0.0
        self.active_keys: set[str] = set()
        self.subscribers: list[queue.Queue] = []

    def ingest(self, raw: dict, source: str | None = None) -> dict:
        frame = validate_frame(raw)
        if source:
            frame["source"] = source
        alerts = evaluate_alerts(frame)
        with self.lock:
            self.frame_count += 1
            self.last_rx = now_s()
            frame["frame"] = self.frame_count
            frame["alerts"] = [a["key"] for a in alerts]
            self.latest = frame
            self.history.append(frame)
            keys = {a["key"] for a in alerts}
            for a in alerts:
                if a["key"] not in self.active_keys:
                    self.alerts.append({
                        "ts": frame["ts"], "key": a["key"], "text": a["text"],
                        "level": a["level"], "frame": self.frame_count,
                    })
            self.active_keys = keys
            for q in list(self.subscribers):
                try:
                    q.put_nowait(frame)
                except queue.Full:
                    pass
        return frame

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "latest": self.latest,
                "frames": self.frame_count,
                "alerts": list(self.alerts),
                "history": list(self.history),
            }

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=20)
        with self.lock:
            self.subscribers.append(q)
        return q

    def unsubscribe(self, q: queue.Queue) -> None:
        with self.lock:
            if q in self.subscribers:
                self.subscribers.remove(q)


# ---------------------------------------------------------------- simulator
def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def simulate_frames(start_ts: float | None = None, loop_s: float = 90.0):
    """Yield one demo flight frame per call (generator) for tests and demo.

    A small lawnmower path over the Al Mirfa coast. Every 45 s a gas/PM plume
    passes for 9 s so the alert engine can be seen working.
    """
    t0 = now_s() if start_ts is None else start_ts
    phase = 0.0
    while True:
        t = phase % loop_s
        cycle = phase % 45.0
        plume = 35.0 <= cycle < 44.0
        plume_k = math.sin((cycle - 35.0) / 9.0 * math.pi) if plume else 0.0
        leg = (t % 45.0) / 45.0
        lat = 24.3450 + 0.010 * leg
        lon = 54.0150 + 0.012 * math.sin(t / 45.0 * math.pi)
        wx = 0.5 - leg
        frame = {
            "ts": t0 + phase,
            "source": "sim",
            "lat": round(lat, 6),
            "lon": round(lon, 6),
            "alt_m": round(70 + 45 * leg, 1),
            "speed_ms": round(17 + 2 * math.sin(phase / 4), 1),
            "heading_deg": round((95 + 8 * wx) % 360, 1),
            "temp_c": round(27.0 + 0.8 * math.sin(phase / 9) + 4.0 * plume_k, 2),
            "humidity_pct": round(52.0 - 6 * math.sin(phase / 11) + 5 * plume_k, 1),
            "pressure_hpa": round(1011.0 + 1.5 * math.sin(phase / 15) - 0.2 * (70 + 45 * leg), 1),
            "gas_raw": round(_lerp(790, 430, plume_k) + 3 * math.sin(phase * 1.7), 0),
            "pm1_0": round(14 + 2 * math.sin(phase / 5) + 30 * plume_k, 1),
            "pm2_5": round(16 + 3 * math.sin(phase / 5) + 55 * plume_k, 1),
            "pm10": round(27 + 4 * math.sin(phase / 6) + 90 * plume_k, 1),
            "co2_ppm": round(455 + 12 * math.sin(phase / 7) + 320 * plume_k, 0),
            "battery_v": round(16.4 - 0.0025 * phase, 2),
            "rssi_dbm": round(-62 - 8 * abs(math.sin(phase / 6)), 0),
            "sats": 15,
            "link_ok": True,
        }
        yield frame
        phase += 0.2  # 5 Hz


class Simulator(threading.Thread):
    def __init__(self, state: TelemetryState, rate_hz: float = 5.0):
        super().__init__(daemon=True, name="mercury-sim")
        self.state = state
        self.interval = 1.0 / rate_hz
        self._stop = threading.Event()

    def run(self) -> None:
        gen = simulate_frames()
        while not self._stop.is_set():
            self.state.ingest(next(gen), source="sim")
            time.sleep(self.interval)

    def stop(self) -> None:
        self._stop.set()


# ---------------------------------------------------------------- HTTP server
class MercuryHandler(BaseHTTPRequestHandler):
    state: TelemetryState = TelemetryState()  # set on the server class

    def log_message(self, fmt: str, *args) -> None:  # keep console quiet
        if getattr(self.server, "verbose", False):
            super().log_message(fmt, *args)

    def _json(self, obj, status: int = 200) -> None:
        body = json.dumps(obj).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _file(self, path: Path) -> None:
        if not path.is_file():
            self.send_error(404, "Not found")
            return
        ctype = mimetypes.guess_type(str(path))[0] or "application/octet-stream"
        if ctype.startswith("text/") or ctype in ("application/javascript", "application/json"):
            ctype += "; charset=utf-8"
        body = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        url = urlparse(self.path)
        route = url.path
        state: TelemetryState = self.server.state  # type: ignore[attr-defined]
        if route in ("/", "/index.html"):
            self._file(STATIC / "index.html")
        elif route.startswith("/static/"):
            rel = route[len("/static/"):]
            target = (STATIC / rel).resolve()
            if STATIC.resolve() not in target.parents:
                self.send_error(403, "Forbidden")
                return
            self._file(target)
        elif route == "/api/health":
            snap = state.snapshot()
            self._json({
                "ok": True, "name": "Mercury Ground Station", "frames": snap["frames"],
                "source": (snap["latest"] or {}).get("source"), "time": now_s(),
            })
        elif route == "/api/latest":
            snap = state.snapshot()
            if snap["latest"] is None:
                self._json({"latest": None, "frames": 0})
            else:
                self._json(snap["latest"])
        elif route == "/api/history":
            qs = parse_qs(url.query)
            n = int(qs.get("n", ["300"])[0])
            n = max(1, min(900, n))
            self._json({"frames": state.snapshot()["history"][-n:]})
        elif route == "/api/alerts":
            self._json({"alerts": state.snapshot()["alerts"]})
        elif route == "/api/stream":
            self._sse(state)
        else:
            self.send_error(404, "Not found")

    def _sse(self, state: TelemetryState) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        q = state.subscribe()
        try:
            last = None
            while True:
                try:
                    frame = q.get(timeout=1.0)
                    last = frame
                    payload = json.dumps(frame)
                    self.wfile.write(f"event: telemetry\ndata: {payload}\n\n".encode("utf-8"))
                    self.wfile.flush()
                except queue.Empty:
                    if last is not None:
                        self.wfile.write(b": keep-alive\n\n")
                        self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        finally:
            state.unsubscribe(q)

    def do_POST(self) -> None:  # noqa: N802
        url = urlparse(self.path)
        state: TelemetryState = self.server.state  # type: ignore[attr-defined]
        if url.path != "/api/telemetry":
            self.send_error(404, "Not found")
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0 or length > 65536:
                raise ValueError("bad length")
            raw = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(raw, dict):
                raise ValueError("frame must be a JSON object")
        except (ValueError, json.JSONDecodeError) as exc:
            self._json({"ok": False, "error": str(exc)}, status=400)
            return
        frame = state.ingest(raw, source="external")
        self._json({"ok": True, "frame": frame}, status=201)


def make_server(host: str = "127.0.0.1", port: int = 8765,
                state: TelemetryState | None = None) -> ThreadingHTTPServer:
    srv = ThreadingHTTPServer((host, port), MercuryHandler)
    srv.state = state or TelemetryState()  # type: ignore[attr-defined]
    srv.verbose = False  # type: ignore[attr-defined]
    srv.daemon_threads = True
    return srv


def main() -> None:
    ap = argparse.ArgumentParser(description="Mercury Ground Station server")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--source", choices=("sim", "idle"), default="sim")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    state = TelemetryState()
    srv = make_server(args.host, args.port, state)
    srv.verbose = args.verbose  # type: ignore[attr-defined]
    sim = Simulator(state) if args.source == "sim" else None
    if sim:
        sim.start()
    print(f"Mercury Ground Station on http://{args.host}:{args.port}  (source={args.source})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if sim:
            sim.stop()
        srv.server_close()


if __name__ == "__main__":
    main()
