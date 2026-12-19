// Telemetry: one JSON line per frame over USB serial (matches serial_bridge.py).
#pragma once
#include <stdint.h>

struct TelemetryData {
  float roll_deg;
  float pitch_deg;
  float yaw_deg;
  float alt_m;
  float temp_c;
  float humidity_pct;
  float pressure_hpa;
  float co2_ppm;
  float battery_v;
  float rssi_dbm;
  int sats;
  bool failsafe;
  bool imu_ok;
  bool link_ok;
};

void telemetrySend(const TelemetryData& d);
