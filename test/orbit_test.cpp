#include "../src/orbit.hpp"
#include <cstdlib>
#include <iostream>

void check(bool ok) {
  if (!ok) std::abort();
}

int main() {
  for (double period : {3.0, 3.2, 3.5, 4.0, 6.0}) {
    for (double sign : {-1.0, 1.0}) {
      for (int laps : {2, 10}) {
        orbit::Profile profile(period, laps);
        const double start = 3.13;
        orbit::Counter count{start, 0};
        double measured = 0;
        for (int i = 0; i <= std::ceil(profile.duration * 50); ++i) {
          const double t = i / 50.0;
          const auto m = profile.sample(t);
          const double a = start + sign * m.angle;
          measured = count.update(std::atan2(std::sin(a), std::cos(a)), sign);
          check(std::abs(measured - m.angle / orbit::tau) < 1e-10);
          check(m.speed >= 0 && m.speed <= profile.omega);
          const double h = 1e-5;
          const auto left = profile.sample(t - h), right = profile.sample(t + h);
          check(std::abs((right.angle - left.angle) / (2*h) - m.speed) < 1e-7);
          check(std::abs((right.speed - left.speed) / (2*h) - m.accel) < 1e-4);
        }
        check(measured >= laps && measured < laps + 0.06);
        check(profile.sample(profile.duration).speed == 0);
        check(profile.sample(profile.duration).accel == 0);
        check(count.update(start - sign * 0.1, sign) < laps);
      }
    }
  }
  std::cout << "Orbit tests passed" << std::endl;
}
