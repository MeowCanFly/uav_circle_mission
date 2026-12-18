#pragma once
#include <algorithm>
#include <cmath>

namespace orbit {
constexpr double tau = 6.28318530717958647692;

struct Motion {
  double angle, speed, accel;
};

// Integrate a raised-cosine angular speed. Mirror the entry for braking.
// A short overrun keeps the endpoint beyond the measured start ray.
struct Profile {
  double omega, ramp, distance, duration;

  Profile(double period, int laps)
      : omega(tau / period), ramp(std::min(1.2, period / 2)),
        distance(tau * (laps + 0.05)), duration(distance / omega + ramp) {}

  Motion sample(double t) const {
    if (t <= 0) return {0, 0, 0};
    if (t >= duration) return {distance, 0, 0};
    const double u = std::min(t, duration - t);
    if (u >= ramp) return {omega * (t - ramp / 2), omega, 0};
    const double k = tau / (2 * ramp);
    const double angle = omega * (u - std::sin(k * u) / k) / 2;
    const double speed = omega * (1 - std::cos(k * u)) / 2;
    const double accel = omega * k * std::sin(k * u) / 2;
    return t <= ramp ? Motion{angle, speed, accel}
                     : Motion{distance - angle, speed, -accel};
  }
};

struct Counter {
  double previous, radians;
  double update(double angle, double sign) {
    radians += sign * std::remainder(angle - previous, tau);
    previous = angle;
    return radians / tau;
  }
};
}  // namespace orbit
