// Torque law of the haptic mode, without ROS (unit-tested in test/test_haptic_law.cpp).
//
// error = sim arm - real arm (rad, per joint), as the twin measured it: about zero while the sim arm
// moves freely, the depth the real arm pushes "into" a sim object while the sim arm is blocked.
//   tau = gain * k * deadband(error) - d * dq
// clamped to max_torque per joint, and changing by at most max_torque_rate (N*m/s). On top of
// this the robot compensates its own gravity, so tau = 0 is freedrive.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace fr3_haptic_controller {

constexpr std::size_t kJoints = 7;
using Vec7 = std::array<double, kJoints>;

struct HapticParams {
  Vec7 k{};                       // N*m/rad at gain 1
  Vec7 d{};                       // N*m*s/rad, always applied (light damping)
  Vec7 max_torque{};              // N*m
  double deadband = 0.01;         // rad: smaller errors are ignored (drive lag, noise)
  double max_torque_rate = 300.0; // N*m/s
};

inline double deadband(double e, double band) {
  if (e > band) return e - band;
  if (e < -band) return e + band;
  return 0.0;
}

inline Vec7 haptic_torque(const HapticParams& p, const Vec7& error, const Vec7& dq, double gain,
                          const Vec7& previous, double dt) {
  Vec7 tau{};
  const double step = p.max_torque_rate * std::max(dt, 0.0);
  for (std::size_t i = 0; i < kJoints; ++i) {
    double t = gain * p.k[i] * deadband(error[i], p.deadband) - p.d[i] * dq[i];
    t = std::clamp(t, -p.max_torque[i], p.max_torque[i]);
    tau[i] = std::clamp(t, previous[i] - step, previous[i] + step);
  }
  return tau;
}

// Move `value` toward `target` by at most rate * dt.
inline double ramp(double value, double target, double rate, double dt) {
  const double step = rate * std::max(dt, 0.0);
  return value + std::clamp(target - value, -step, step);
}

inline double max_abs(const Vec7& v) {
  double m = 0.0;
  for (double x : v) m = std::max(m, std::abs(x));
  return m;
}

}  // namespace fr3_haptic_controller
