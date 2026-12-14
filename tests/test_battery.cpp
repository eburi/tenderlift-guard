// c++ -std=c++17 -Wall -I. tests/test_battery.cpp -o /tmp/tb && /tmp/tb
#include "tenderlift_battery.h"
#include <cassert>
#include <cstdio>

using namespace tlg;

static bool near(float a, float b) { return std::fabs(a - b) < 0.01f; }

int main() {
  assert(near(lipo_soc(4.25f), 100));
  assert(near(lipo_soc(4.20f), 100));
  assert(near(lipo_soc(3.80f), 50));
  assert(near(lipo_soc(3.85f), 57.5f));
  assert(near(lipo_soc(3.30f), 0));
  assert(near(lipo_soc(3.00f), 0));
  for (float v = 3.0f, last = -1; v < 4.3f; v += 0.005f) {  // monotonic
    float s = lipo_soc(v);
    assert(s >= last && s >= 0 && s <= 100);
    last = s;
  }
  assert(battery_status(NAN) == Bat::ABSENT);
  assert(battery_status(0.3f) == Bat::ABSENT);
  assert(battery_status(4.18f) == Bat::EXTERNAL);
  assert(battery_status(3.90f) == Bat::DISCHARGING);
  assert(battery_status(3.64f) == Bat::LOW);
  assert(battery_status(3.40f) == Bat::CRITICAL);
  std::printf("battery: all tests passed\n");
  return 0;
}
