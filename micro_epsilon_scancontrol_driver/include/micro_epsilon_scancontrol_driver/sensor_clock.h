#ifndef _SCANCONTROL_SENSOR_CLOCK_H_
#define _SCANCONTROL_SENSOR_CLOCK_H_

#include <cmath>
#include <cstdint>
#include <deque>
#include <utility>

namespace scancontrol_driver
{
/*
    Maps a scanCONTROL's shutter times onto the host clock.

    The sensor's clock runs free from power-on and wraps every 128 s (7-bit seconds field, see
    Timestamp2TimeAndCount); it cannot be set and has no PTP. A profile reaches the host at
    sensor_time + offset + delay, where delay (processing, GigE, scheduling) is never negative but
    jitters. The smallest host - sensor over a sliding window is therefore offset + the minimum
    delay: stamps keep the sensor's even pacing and carry only that constant bias, which the
    driver's latency_offset parameter calibrates out.
*/
class SensorClock
{
public:
  static constexpr double kWrapS = 128.0;

  // window_ns must be well under 128 s: see ToHost
  explicit SensorClock(int64_t window_ns) : window_ns_(window_ns)
  {
  }

  // Wraps a sensor-clock interval into [0, 128) s.
  static double Wrap(double s)
  {
    return s - kWrapS * std::floor(s / kWrapS);
  }

  // sensor_s: a time on the wrapping sensor clock, in s. host_ns: when its profile reached the host.
  // Returns sensor_s on the host clock, in ns. Call once per profile, in order.
  int64_t ToHost(double sensor_s, int64_t host_ns)
  {
    if (!started_)
    {
      started_ = true;
      unwrapped_s_ = Wrap(sensor_s);
    }
    else
    {
      // A pause long enough to hide whole wraps (transfer stopped >= 128 s) miscounts them, but it also
      // outlasts the window, so the offset re-anchors from that profile on.
      unwrapped_s_ += Wrap(sensor_s - last_sensor_s_);
    }
    last_sensor_s_ = sensor_s;

    const int64_t sensor_ns = std::llround(unwrapped_s_ * 1e9);
    const int64_t offset_ns = host_ns - sensor_ns;
    // Sliding-window minimum: a deque of offsets increasing front to back, oldest at the front.
    // ponytail: the offset is held constant across the window, so clock drift between sensor and host
    // biases it by up to drift x window (measured 1-1.7 ppm on the KSR profilers: <= ~9 us at 5 s);
    // fit the rate as well if that ever matters.
    while (!window_.empty() && window_.back().second >= offset_ns)
      window_.pop_back();
    window_.emplace_back(host_ns, offset_ns);
    while (window_.front().first < host_ns - window_ns_)
      window_.pop_front();
    return sensor_ns + window_.front().second;
  }

private:
  int64_t window_ns_;
  bool started_ = false;
  double unwrapped_s_ = 0.0;
  double last_sensor_s_ = 0.0;
  std::deque<std::pair<int64_t, int64_t>> window_;  // (host_ns, offset_ns)
};

}  // namespace scancontrol_driver

#endif  // _SCANCONTROL_SENSOR_CLOCK_H_
