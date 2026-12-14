// Tenderlift Guard - LiPo state of charge from the cell voltage.
// No ESPHome dependency; desk test in tests/test_battery.cpp.
#pragma once
#include <cmath>

namespace tlg {

// Open-circuit LiPo curve, volts -> percent. Adjust here only.
struct SocPoint {
  float v;
  float pct;
};
static const SocPoint SOC_CURVE[] = {
    {3.30f, 0},  {3.50f, 5},  {3.60f, 10}, {3.65f, 20}, {3.70f, 30}, {3.75f, 40},
    {3.80f, 50}, {3.90f, 65}, {4.00f, 80}, {4.10f, 90}, {4.20f, 100},
};
static const int SOC_POINTS = sizeof(SOC_CURVE) / sizeof(SOC_CURVE[0]);

inline float lipo_soc(float v) {
  if (std::isnan(v))
    return NAN;
  if (v <= SOC_CURVE[0].v)
    return 0;
  if (v >= SOC_CURVE[SOC_POINTS - 1].v)
    return 100;
  for (int i = 1; i < SOC_POINTS; i++) {
    if (v <= SOC_CURVE[i].v) {
      const SocPoint &a = SOC_CURVE[i - 1], &b = SOC_CURVE[i];
      return a.pct + (v - a.v) * (b.pct - a.pct) / (b.v - a.v);
    }
  }
  return 100;
}

enum class Bat { ABSENT, EXTERNAL, DISCHARGING, LOW, CRITICAL };

static const float BAT_ABSENT_V = 2.5f;    // below: no cell on the connector
static const float BAT_EXTERNAL_V = 4.15f;  // at or above: charging or on external power
static const float BAT_LOW_PCT = 20;
static const float BAT_CRITICAL_PCT = 5;

// Best effort: the V3 has no readable charge-status pin, so "external" is a
// voltage heuristic and the SOC reads high while charging.
inline Bat battery_status(float v) {
  if (std::isnan(v) || v < BAT_ABSENT_V)
    return Bat::ABSENT;
  if (v >= BAT_EXTERNAL_V)
    return Bat::EXTERNAL;
  float soc = lipo_soc(v);
  if (soc < BAT_CRITICAL_PCT)
    return Bat::CRITICAL;
  if (soc < BAT_LOW_PCT)
    return Bat::LOW;
  return Bat::DISCHARGING;
}

inline const char *battery_status_name(Bat b) {
  switch (b) {
    case Bat::ABSENT:
      return "absent";
    case Bat::EXTERNAL:
      return "charging / on external power";
    case Bat::DISCHARGING:
      return "discharging";
    case Bat::LOW:
      return "low";
    default:
      return "critical";
  }
}

}  // namespace tlg
