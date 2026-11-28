// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/core/noise.ts: smooth, deterministic 1D value noise.
#pragma once

#include <cmath>
#include <cstdint>

namespace loco {

class SmoothNoise {
 public:
  explicit SmoothNoise(double seed) : seed_(static_cast<uint32_t>(seed)) {}

  // Value in [-1, 1] of channel `channel` at time `t` (in "cycles").
  double sample(int channel, double t) const {
    return (octave(channel, t) * 2 + octave(channel + 1000, t * 2.3)) / 3;
  }

 private:
  double octave(int channel, double t) const {
    const int i = static_cast<int>(std::floor(t));
    const double f = t - i;
    const double u = f * f * f * (f * (f * 6 - 15) + 10);
    const double a = hash(channel, i);
    const double b = hash(channel, i + 1);
    return a + (b - a) * u;
  }

  // Integer -> pseudo-random value in [-1, 1] (integer hash, stateless).
  // NOTE: TS uses Math.imul (32-bit wrap) and `>>> 0` (ToUint32). The C++
  // version uses uint32_t arithmetic, which wraps the same way; the seed
  // conversion differs from ToUint32 for negative or huge seeds (seeds used
  // in practice are small positive integers).
  double hash(int channel, int i) const {
    uint32_t h = seed_ ^ (static_cast<uint32_t>(channel + 0x9e3779b9) * 0x85ebca6bu) ^
                 (static_cast<uint32_t>(i) * 0xc2b2ae35u);
    h = (h ^ (h >> 16)) * 0x7feb352du;
    h = (h ^ (h >> 15)) * 0x846ca68bu;
    h ^= h >> 16;
    return (static_cast<double>(h) / 0xffffffffu) * 2 - 1;
  }

  uint32_t seed_;
};

}  // namespace loco
