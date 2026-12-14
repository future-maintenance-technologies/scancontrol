#include <gtest/gtest.h>

#include <cstdint>

#include "micro_epsilon_scancontrol_driver/sensor_clock.h"

using scancontrol_driver::SensorClock;

// 100 Hz profiles from a sensor clock 37 s behind host time at power-on. Each one arrives after
// 2 ms plus up to 3 ms of jitter (every 10th with none), with one 15 ms stall every 50 profiles.
// Over 300 s the sensor clock wraps twice, and a 200 s transfer pause spans more wraps.
TEST(SensorClock, StampsCaptureTimeThroughWrapsJitterAndPauses)
{
  SensorClock clock(1'000'000'000);
  const int64_t host_at_sensor_zero_ns = 1'800'000'000'000'000'000 + 37'000'000'000;
  const int64_t min_delay_ns = 2'000'000;

  auto run = [&](int64_t first, int64_t last) {
    for (int64_t i = first; i < last; ++i)
    {
      const int64_t capture_ns = i * 10'000'000;  // true capture time, sensor clock, unwrapped
      const int64_t delay_ns = min_delay_ns + (i % 10 ? (i * 2654435761 % 3'000'000) : 0) + (i % 50 == 1 ? 15'000'000 : 0);
      const int64_t stamp = clock.ToHost(SensorClock::Wrap(capture_ns * 1e-9), host_at_sensor_zero_ns + capture_ns + delay_ns);
      // Once the window has seen a minimum-delay profile, only that constant delay is left
      if (i > first + 100)
        ASSERT_NEAR(stamp - (host_at_sensor_zero_ns + capture_ns), min_delay_ns, 10'000) << "profile " << i;
    }
  };
  run(0, 30'000);           // 300 s
  run(50'000, 60'000);      // resume after a 200 s pause
}

TEST(SensorClock, WrapKeepsIntervalsPositive)
{
  EXPECT_DOUBLE_EQ(SensorClock::Wrap(0.5 - 127.5), 1.0);  // shutter closed after the wrap
  EXPECT_DOUBLE_EQ(SensorClock::Wrap(128.25), 0.25);
}
