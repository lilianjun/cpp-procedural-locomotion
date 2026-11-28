// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/core/spring.ts: single-value damped spring.
#pragma once

#include <algorithm>
#include <cmath>

namespace loco {

// Single-value damped spring (angle, distance...): chases its target with inertia.
struct Spring {
  double target = 0;
  double value = 0;
  double velocity = 0;
};

inline Spring createSpring() { return Spring{}; }

// Puts the spring at its target, at rest (at the start or after a teleport).
inline void snapSpring(Spring& spring) {
  spring.value = spring.target;
  spring.velocity = 0;
}

// Advances the spring by `dt` seconds (angular frequency `w` rad/s, damping
// `zeta`; 1 = no overshoot). Semi-implicit integration in steps of at most
// 1/120 s and with w*h <= 0.5.
inline void stepSpring(Spring& spring, double w, double zeta, double dt) {
  if (!(dt > 0)) return;
  const int steps = std::max(static_cast<int>(std::ceil(dt * 120 - 1e-9)),
                             static_cast<int>(std::ceil((dt * w) / 0.5)));
  const double h = dt / steps;
  for (int i = 0; i < steps; i++) {
    spring.velocity += (w * w * (spring.target - spring.value) - 2 * zeta * w * spring.velocity) * h;
    spring.value += spring.velocity * h;
  }
}

}  // namespace loco
