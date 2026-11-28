// Port of tests/helpers/turnAnalysis.ts.
#include "helpers/turn_analysis.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace loco::test {

namespace {
const double kDeg = 180.0 / M_PI;

// Horizontal angle (rad) of the forward normal of the left -> right line.
double facingOf(const Vec3& left, const Vec3& right) {
  Vec3 d = left - right;
  return std::atan2(-d.z, d.x);
}

std::vector<double> unwrap(const std::vector<double>& angles) {
  std::vector<double> out;
  if (angles.empty()) return out;
  out.push_back(angles[0]);
  for (size_t i = 1; i < angles.size(); ++i) {
    double d = angles[i] - angles[i - 1];
    out.push_back(out[i - 1] + std::atan2(std::sin(d), std::cos(d)));
  }
  return out;
}

std::vector<double> smooth(const std::vector<double>& values, int radius) {
  std::vector<double> out(values.size());
  for (size_t i = 0; i < values.size(); ++i) {
    double sum = 0;
    int n = 0;
    for (int j = std::max(0, static_cast<int>(i) - radius);
         j <= std::min(static_cast<int>(values.size()) - 1, static_cast<int>(i) + radius); ++j) {
      sum += values[j];
      n++;
    }
    out[i] = sum / n;
  }
  return out;
}
}  // namespace

std::vector<Turn> analyzeTurns(const LandmarkSeries& series, double minAngle) {
  const auto& frames = series.frames;
  double dt = series.dt;
  int n = static_cast<int>(frames.size());
  int r = std::max(1, static_cast<int>(std::round(0.08 / dt)));
  std::vector<double> pelvisRaw(n), chestRaw(n);
  for (int i = 0; i < n; ++i) {
    pelvisRaw[i] = facingOf(frames[i].hip[0], frames[i].hip[1]);
    chestRaw[i] = facingOf(frames[i].shoulder[0], frames[i].shoulder[1]);
  }
  std::vector<double> pelvis = smooth(unwrap(pelvisRaw), r);
  std::vector<double> chest = smooth(unwrap(chestRaw), r);
  std::vector<double> rate(n);
  for (int i = 0; i < n; ++i) {
    rate[i] = (pelvis[std::min(n - 1, i + 1)] - pelvis[std::max(0, i - 1)]) / (2 * dt);
  }
  std::vector<double> speed(n);
  for (int i = 0; i < n; ++i) {
    const Vec3& a = frames[std::max(0, i - r)].pelvis;
    const Vec3& b = frames[std::min(n - 1, i + r)].pelvis;
    speed[i] = std::hypot(b.x - a.x, b.z - a.z) / ((std::min(n - 1, i + r) - std::max(0, i - r)) * dt);
  }
  // Landings and orientation of each foot.
  std::array<std::vector<double>, 2> footYaw;
  std::array<std::vector<char>, 2> planted;
  for (int s = 0; s < 2; ++s) {
    std::vector<double> raw(n);
    for (int i = 0; i < n; ++i) {
      Vec3 d = frames[i].toe[s] - frames[i].ankle[s];
      raw[i] = std::atan2(d.x, d.z);
    }
    footYaw[s] = unwrap(raw);
    planted[s].assign(n, 0);
    for (int i = 0; i < n; ++i) {
      const Vec3& a = frames[std::max(0, i - r)].ankle[s];
      const Vec3& b = frames[std::min(n - 1, i + r)].ankle[s];
      planted[s][i] =
          std::hypot(b.x - a.x, b.z - a.z) / ((std::min(n - 1, i + r) - std::max(0, i - r)) * dt) < 0.25;
    }
  }

  // Turning stretches (gaps under 0.4 s joined).
  std::vector<std::pair<int, int>> segments;
  int start = -1;
  int lastTurning = -1;
  for (int i = 0; i < n; ++i) {
    if (std::abs(rate[i]) * kDeg > 25) {
      if (start < 0) start = i;
      lastTurning = i;
    } else if (start >= 0 && (i - lastTurning) * dt > 0.4) {
      segments.push_back({start, lastTurning});
      start = -1;
    }
  }
  if (start >= 0) segments.push_back({start, lastTurning});

  std::vector<Turn> turns;
  for (const auto& seg : segments) {
    int a = seg.first, b = seg.second;
    double total = pelvis[b] - pelvis[a];
    if (std::abs(total) * kDeg < minAngle) continue;
    auto at = [&](const std::vector<double>& s, double fraction) {
      for (int i = a; i <= b; ++i) {
        if ((s[i] - pelvis[a]) / total >= fraction) return i;
      }
      return b;
    };
    int s0 = at(pelvis, 0.1);
    int s1 = at(pelvis, 0.9);
    Vec3 approachFrom = frames[std::max(0, a - static_cast<int>(std::round(1 / dt)))].pelvis;
    Vec3 approach = frames[a].pelvis - approachFrom;
    approach.y = 0;
    if (approach.lengthSq() < 1e-6) approach.set(std::sin(pelvis[a]), 0, std::cos(pelvis[a]));
    approach.normalize();
    double lateral = 0;
    double minSpeed = std::numeric_limits<double>::infinity();
    for (int i = a; i <= b; ++i) {
      Vec3 d = frames[i].pelvis - frames[a].pelvis;
      lateral = std::max(lateral, std::abs(d.x * approach.z - d.z * approach.x));
      minSpeed = std::min(minSpeed, speed[i]);
    }
    // Steps: landings between 10 and 90 % of the turn (and a little after,
    // for the one that finishes it).
    int steps = 0;
    std::vector<double> stepTurns;
    double pivot = 0;
    for (int s = 0; s < 2; ++s) {
      int lastLanding = -1;
      int lo = std::max(1, a - static_cast<int>(std::round(0.6 / dt)));
      int hi = std::min(n - 1, b + static_cast<int>(std::round(0.3 / dt)));
      for (int i = lo; i <= hi; ++i) {
        if (planted[s][i] && !planted[s][i - 1]) {
          if (i >= s0 && i <= s1 + static_cast<int>(std::round(0.3 / dt))) {
            steps++;
            if (lastLanding >= 0) stepTurns.push_back(std::abs(footYaw[s][i] - footYaw[s][lastLanding]) * kDeg);
          }
          lastLanding = i;
        }
      }
      // Pivot: turn of the foot while it stays planted, within the turn.
      int from = -1;
      for (int i = a; i <= b + 1 && i < n; ++i) {
        if (planted[s][i] && from < 0) from = i;
        if ((!planted[s][i] || i == b + 1 || i == n - 1) && from >= 0) {
          pivot = std::max(pivot, std::abs(footYaw[s][i - 1] - footYaw[s][from]) * kDeg);
          from = -1;
        }
      }
    }
    int chestMid = b;
    for (int i = a; i <= b; ++i) {
      if ((chest[i] - chest[a]) / total >= 0.5) {
        chestMid = i;
        break;
      }
    }
    Turn turn;
    turn.angle = std::abs(total) * kDeg;
    turn.duration = (s1 - s0) * dt;
    turn.steps = steps;
    turn.stepTurn = 0;
    if (!stepTurns.empty()) {
      double sum = 0;
      for (double v : stepTurns) sum += v;
      turn.stepTurn = sum / stepTurns.size();
    }
    turn.pivot = pivot;
    turn.minSpeed = minSpeed;
    turn.lateral = lateral;
    turn.chestLead = (at(pelvis, 0.5) - chestMid) * dt;
    double peak = 0;
    for (int i = a; i <= b; ++i) peak = std::max(peak, std::abs(rate[i]));
    turn.peakRate = peak * kDeg;
    turns.push_back(turn);
  }
  return turns;
}

}  // namespace loco::test
