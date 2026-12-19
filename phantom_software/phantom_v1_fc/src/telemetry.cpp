#include "telemetry.h"

#include <Arduino.h>

void telemetrySend(const TelemetryData& d) {
  Serial.print(F("{\"ts\":"));
  Serial.print(static_cast<unsigned long>(millis()));
  Serial.print(F(",\"roll_deg\":")); Serial.print(d.roll_deg, 2);
  Serial.print(F(",\"pitch_deg\":")); Serial.print(d.pitch_deg, 2);
  Serial.print(F(",\"yaw_deg\":")); Serial.print(d.yaw_deg, 1);
  Serial.print(F(",\"alt_m\":")); Serial.print(d.alt_m, 1);
  Serial.print(F(",\"temp_c\":")); Serial.print(d.temp_c, 2);
  Serial.print(F(",\"humidity_pct\":")); Serial.print(d.humidity_pct, 1);
  Serial.print(F(",\"pressure_hpa\":")); Serial.print(d.pressure_hpa, 1);
  Serial.print(F(",\"co2_ppm\":")); Serial.print(d.co2_ppm, 0);
  Serial.print(F(",\"battery_v\":")); Serial.print(d.battery_v, 2);
  Serial.print(F(",\"rssi_dbm\":")); Serial.print(d.rssi_dbm, 0);
  Serial.print(F(",\"sats\":")); Serial.print(d.sats);
  Serial.print(F(",\"failsafe\":")); Serial.print(d.failsafe ? F("true") : F("false"));
  Serial.print(F(",\"imu_ok\":")); Serial.print(d.imu_ok ? F("true") : F("false"));
  Serial.print(F(",\"link_ok\":")); Serial.print(d.link_ok ? F("true") : F("false"));
  Serial.print(F(",\"source\":\"teensy\"}\n"));
}
