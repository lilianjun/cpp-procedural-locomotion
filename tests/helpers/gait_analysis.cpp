// Port of tests/helpers/gaitAnalysis.ts.
#include "helpers/gait_analysis.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace loco::test {

namespace {
const double kDegrees = 180.0 / M_PI;
const double kG = 9.81;
const Vec3 kUp(0, 1, 0);

Vec3 horizontal(const Vec3& v) { return Vec3(v.x, 0, v.z); }
double angleBetween(const Vec3& a, const Vec3& b) { return a.angleTo(b) * kDegrees; }
// Angle of `v` in the sagittal plane (forward/up), measured from the
// downward vertical; + forward.
double sagittal(const Vec3& v, const Vec3& fwd) { return std::atan2(v.dot(fwd), -v.dot(kUp)) * kDegrees; }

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

// Indices of local maxima in a +/-`radius` frame window.
std::vector<int> peaks(const std::vector<double>& values, int radius) {
  std::vector<int> out;
  for (int i = radius; i < static_cast<int>(values.size()) - radius; ++i) {
    bool best = true;
    for (int j = i - radius; j <= i + radius && best; ++j) {
      if (values[j] > values[i]) best = false;
    }
    if (best && (out.empty() || i - out.back() > radius)) out.push_back(i);
  }
  return out;
}

// Resamples `values[a..b]` to SAMPLES points (linear interpolation).
std::vector<double> resample(const std::vector<double>& values, int a, int b) {
  std::vector<double> out(kSamples);
  for (int k = 0; k < kSamples; ++k) {
    double x = a + (static_cast<double>(b - a) * k) / (kSamples - 1);
    int i = std::min(static_cast<int>(std::floor(x)), static_cast<int>(values.size()) - 2);
    double t = x - i;
    out[k] = values[i] * (1 - t) + values[i + 1] * t;
  }
  return out;
}

// Removes the linear trend of a cycle curve (what the body advances or
// drifts in a cycle) and its mean.
std::vector<double> detrend(const std::vector<double>& curve) {
  int n = static_cast<int>(curve.size()) - 1;
  auto line = [&](int k) { return curve[0] + (curve[n] - curve[0]) * k / n; };
  std::vector<double> flat(curve.size());
  double sum = 0;
  for (size_t k = 0; k < curve.size(); ++k) {
    flat[k] = curve[k] - line(static_cast<int>(k));
    sum += flat[k];
  }
  double mean = sum / curve.size();
  for (auto& v : flat) v -= mean;
  return flat;
}

double wrapDegrees(double a) { return std::fmod(std::fmod(a + 180, 360) + 360, 360) - 180; }

double mean(const std::vector<double>& xs) {
  double s = 0;
  for (double v : xs) s += v;
  return s / std::max<size_t>(xs.size(), 1);
}

double median(std::vector<double> xs) {
  if (xs.empty()) return 0;
  std::sort(xs.begin(), xs.end());
  return xs[xs.size() / 2];
}

int curveIndex(const char* name) {
  for (int i = 0; i < kCurveCount; ++i) {
    if (std::string(kCurveNames[i]) == name) return i;
  }
  return -1;
}

}  // namespace

GaitAnalysis analyzeGait(const LandmarkSeries& series, double from, double to) {
  double dt = series.dt;
  double L = series.legLength;
  const Landmarks& rest = series.rest;
  int first = std::max(0, static_cast<int>(std::round(from / dt)));
  // `to` defaults to +infinity: casting round(inf) to int is UB, so guard it.
  int last = std::isinf(to) ? static_cast<int>(series.frames.size())
                            : std::min(static_cast<int>(series.frames.size()),
                                       static_cast<int>(std::round(to / dt)));
  std::vector<Landmarks> frames(series.frames.begin() + first, series.frames.begin() + last);
  int n = static_cast<int>(frames.size());
  int radius = std::max(1, static_cast<int>(std::round(0.1 / dt)));

  // Direction of travel: horizontal velocity of the pelvis, smoothed
  // (+/-0.25 s).
  int window = std::max(1, static_cast<int>(std::round(0.25 / dt)));
  std::vector<Vec3> forward(n);
  for (int i = 0; i < n; ++i) {
    const Vec3& a = frames[std::max(0, i - window)].pelvis;
    const Vec3& b = frames[std::min(n - 1, i + window)].pelvis;
    Vec3 v = horizontal(b - a);
    forward[i] = v.lengthSq() > 1e-12 ? v.normalize() : Vec3(0, 0, -1);
  }
  std::vector<Vec3> right(n);
  for (int i = 0; i < n; ++i) {
    Vec3 r = forward[i];
    r.cross(kUp);
    right[i] = r;
  }
  std::vector<double> speeds;
  for (int i = 0; i + 1 < n; ++i) {
    speeds.push_back(horizontal(frames[i + 1].pelvis - frames[i].pelvis).length() / dt);
  }
  double speed = mean(speeds);

  // Events of each foot.
  auto ahead = [&](std::function<const Vec3&(const Landmarks&)> point) {
    std::vector<double> raw(n);
    for (int i = 0; i < n; ++i) raw[i] = (point(frames[i]) - frames[i].pelvis).dot(forward[i]);
    return smooth(raw, radius);
  };
  struct Events {
    std::vector<int> strikes;
    std::vector<int> offs;
  };
  std::array<Events, 2> events;
  for (int s = 0; s < 2; ++s) {
    Side side = s == 0 ? Side::kLeft : Side::kRight;
    std::vector<double> heel = ahead([&](const Landmarks& f) -> const Vec3& { return f.ankle[s]; });
    std::vector<double> toeRaw = ahead([&](const Landmarks& f) -> const Vec3& { return f.toe[s]; });
    std::vector<double> toeNeg(n);
    for (int i = 0; i < n; ++i) toeNeg[i] = -toeRaw[i];
    events[s].strikes = peaks(heel, radius * 2);
    events[s].offs = peaks(toeNeg, radius * 2);
    (void)side;
  }

  // Rest angles (depend on how each skeleton is built).
  auto restAnkle = [&](int s) {
    return angleBetween(rest.ankle[s] - rest.knee[s], rest.toe[s] - rest.ankle[s]);
  };
  auto restPitch = [&](int s) {
    Vec3 f = rest.toe[s] - rest.ankle[s];
    return std::atan2(f.y, horizontal(f).length()) * kDegrees;
  };
  // Trunk and neck: rest lean towards where the feet point at rest.
  Vec3 restForward = horizontal((rest.toe[0] - rest.ankle[0]) + (rest.toe[1] - rest.ankle[1]));
  restForward.normalize();
  auto pitchOf = [&](const Vec3& v, const Vec3& fwd) { return std::atan2(v.dot(fwd), v.y) * kDegrees; };
  double restTrunk = pitchOf(rest.chest - rest.pelvis, restForward);
  double restNeck = pitchOf(rest.head - rest.chest, restForward);
  Vec3 restPelvis = (rest.hip[0] + rest.hip[1]) * 0.5 - rest.pelvis;
  double restPelvisPitch = std::atan2(restPelvis.dot(restForward), restPelvis.y) * kDegrees;
  bool pelvisMeasurable = restPelvis.length() > 0.02 * L;
  std::array<double, 2> minToe, minAnkle;
  for (int s = 0; s < 2; ++s) {
    minToe[s] = std::numeric_limits<double>::infinity();
    minAnkle[s] = std::numeric_limits<double>::infinity();
    for (const auto& f : frames) {
      minToe[s] = std::min(minToe[s], f.toe[s].y);
      minAnkle[s] = std::min(minAnkle[s], f.ankle[s].y);
    }
  }

  // Per-frame signals, per side (ipsi = `side`).
  auto signal = [&](int side) {
    int other = 1 - side;
    double lateral = side == 1 ? 1 : -1;
    // Angle of the contra -> ipsi line in the horizontal plane: + when the
    // ipsi side goes forward.
    auto yawOf = [&](const Vec3& a, const Vec3& b, int i) {
      Vec3 v = a - b;
      return std::atan2(v.dot(forward[i]), v.dot(right[i]) * lateral) * kDegrees;
    };
    auto rollOf = [&](const Vec3& a, const Vec3& b) {
      Vec3 v = a - b;
      return std::atan2(v.y, horizontal(v).length()) * kDegrees;
    };
    std::array<std::vector<double>, kCurveCount> out;
    for (auto& v : out) v.assign(n, 0);
    for (int i = 0; i < n; ++i) {
      const Landmarks& f = frames[i];
      const Vec3& fwd = forward[i];
      Vec3 thigh = f.knee[side] - f.hip[side];
      Vec3 shank = f.ankle[side] - f.knee[side];
      Vec3 foot = f.toe[side] - f.ankle[side];
      Vec3 upperArm = f.elbow[side] - f.shoulder[side];
      Vec3 forearm = f.wrist[side] - f.elbow[side];
      Vec3 trunk = f.chest - f.pelvis;
      out[curveIndex("thigh")][i] = sagittal(thigh, fwd);
      out[curveIndex("knee")][i] = angleBetween(thigh, shank);
      out[curveIndex("ankle")][i] = angleBetween(shank, foot) - restAnkle(side);
      out[curveIndex("footPitch")][i] =
          std::atan2(foot.y, horizontal(foot).length()) * kDegrees - restPitch(side);
      out[curveIndex("toeHeight")][i] = (f.toe[side].y - minToe[side]) / L;
      out[curveIndex("ankleHeight")][i] = (f.ankle[side].y - minAnkle[side]) / L;
      out[curveIndex("ankleAhead")][i] = (f.ankle[side] - f.hip[side]).dot(fwd) / L;
      out[curveIndex("hipHeight")][i] = (f.hip[side].y - f.ankle[side].y) / L;
      out[curveIndex("pelvisY")][i] = f.pelvis.y / L;
      out[curveIndex("pelvisX")][i] = 0;  // computed per cycle, with the direction at the cycle start
      out[curveIndex("pelvisYaw")][i] = yawOf(f.hip[side], f.hip[other], i);
      out[curveIndex("pelvisRoll")][i] = rollOf(f.hip[side], f.hip[other]);
      out[curveIndex("trunkYaw")][i] =
          yawOf(f.shoulder[side], f.shoulder[other], i) - yawOf(f.hip[side], f.hip[other], i);
      out[curveIndex("trunkPitch")][i] = pitchOf(trunk, fwd) - restTrunk;
      out[curveIndex("arm")][i] = sagittal(upperArm, fwd);
      out[curveIndex("elbow")][i] = angleBetween(upperArm, forearm);
      Vec3 neck = f.head - f.chest;
      out[curveIndex("neckPitch")][i] = pitchOf(neck, fwd) - restNeck;
      // Pelvis: the vector from its centre to the midpoint of the hips
      // (rigid with it, up or down depending on the skeleton), in the
      // sagittal plane and relative to rest.
      Vec3 pelvis = (f.hip[0] + f.hip[1]) * 0.5 - f.pelvis;
      // If the hips are at the height of the centre (SFU), the vector is
      // null and cannot be measured: 0.
      out[curveIndex("pelvisPitch")][i] =
          pelvisMeasurable ? wrapDegrees(std::atan2(pelvis.dot(fwd), pelvis.y) * kDegrees - restPelvisPitch) : 0;
      out[curveIndex("shoulderRoll")][i] = rollOf(f.shoulder[side], f.shoulder[other]);
      // Frontal plane: angle from the vertical outwards of the ipsi side.
      Vec3 out_ = right[i] * lateral;
      auto frontal = [&](const Vec3& v) { return std::atan2(v.dot(out_), -v.y) * kDegrees; };
      out[curveIndex("armCross")][i] = frontal(upperArm);
      out[curveIndex("forearmCross")][i] = frontal(forearm);
      // With the palm towards the thigh, in the frontal plane the wrist
      // flexes and extends; in the sagittal plane it deviates (towards the
      // thumb or the little finger).
      Vec3 hand = f.hand[side] - f.wrist[side];
      out[curveIndex("wristFrontal")][i] = frontal(hand) - frontal(forearm);
      out[curveIndex("wristSagittal")][i] = sagittal(hand, fwd) - sagittal(forearm, fwd);
    }
    return out;
  };

  static const std::array<const char*, 8> kDetrended = {"pelvisY", "pelvisX", "pelvisPitch", "shoulderRoll",
                                                         "armCross", "forearmCross", "wristFrontal", "wristSagittal"};
  auto isDetrended = [&](const char* name) {
    for (const char* d : kDetrended) {
      if (std::string(d) == name) return true;
    }
    return false;
  };

  std::vector<std::array<std::vector<double>, kCurveCount>> cycles;
  std::vector<double> stance, doubleSupport, armPeak, clearance, widths, durations;

  for (int side = 0; side < 2; ++side) {
    int other = 1 - side;
    auto s = signal(side);
    const Events& ev = events[side];
    std::vector<double> diffs;
    for (size_t i = 1; i < ev.strikes.size(); ++i) diffs.push_back(ev.strikes[i] - ev.strikes[i - 1]);
    double typical = median(diffs);
    for (size_t k = 0; k + 1 < ev.strikes.size(); ++k) {
      int a = ev.strikes[k];
      int b = ev.strikes[k + 1];
      if (b - a < 0.7 * typical || b - a > 1.3 * typical) continue;
      auto findIn = [](const std::vector<int>& v, int lo, int hi) -> int {
        for (int x : v) {
          if (x > lo && x < hi) return x;
        }
        return -1;
      };
      int off = findIn(ev.offs, a, b);
      int otherStrike = findIn(events[other].strikes, a, b);
      int otherOff = findIn(events[other].offs, a, b);
      if (off < 0 || otherStrike < 0 || otherOff < 0) continue;

      // Lateral: relative to the pelvis and the direction at the cycle
      // start (far from the origin, a small change of heading would give
      // huge displacements).
      double lateral = side == 1 ? 1 : -1;
      for (int i = a; i <= b; ++i) {
        s[curveIndex("pelvisX")][i] = (frames[i].pelvis - frames[a].pelvis).dot(right[a]) * lateral / L;
      }
      std::array<std::vector<double>, kCurveCount> cycle;
      for (int c = 0; c < kCurveCount; ++c) {
        cycle[c] = isDetrended(kCurveNames[c]) ? detrend(resample(s[c], a, b)) : resample(s[c], a, b);
      }
      cycles.push_back(cycle);
      durations.push_back((b - a) * dt);
      stance.push_back(static_cast<double>(off - a) / (b - a));
      doubleSupport.push_back(static_cast<double>(otherOff - a + (off - otherStrike)) / (b - a));
      const auto& armCurve = cycle[curveIndex("arm")];
      armPeak.push_back(static_cast<double>(
          static_cast<int>(std::distance(armCurve.begin(), std::max_element(armCurve.begin(), armCurve.end())))) /
          (kSamples - 1));
      // Clearance: minimum of the toe between the maximum knee flexion and
      // the next strike.
      const auto& kneeCurve = cycle[curveIndex("knee")];
      int half = kSamples / 2;
      double kneeMaxVal = *std::max_element(kneeCurve.begin() + half, kneeCurve.end());
      int kneeMax = static_cast<int>(
          std::distance(kneeCurve.begin(), std::find(kneeCurve.begin(), kneeCurve.end(), kneeMaxVal)));
      const auto& toeCurve = cycle[curveIndex("toeHeight")];
      double minToeH = *std::min_element(toeCurve.begin() + kneeMax, toeCurve.begin() + (kSamples - 3));
      clearance.push_back(minToeH);
      const Vec3& ankleA = frames[a].ankle[side];
      const Vec3& ankleB = frames[otherStrike].ankle[other];
      widths.push_back(std::abs((ankleA - ankleB).dot(right[a])) / L);
    }
  }

  GaitAnalysis result;
  for (int c = 0; c < kCurveCount; ++c) {
    result.curves[c].assign(kSamples, 0);
    result.spread[c].assign(kSamples, 0);
    for (int k = 0; k < kSamples; ++k) {
      std::vector<double> vals;
      for (const auto& cy : cycles) vals.push_back(cy[c][k]);
      result.curves[c][k] = mean(vals);
      double sq = 0;
      for (double v : vals) sq += (v - result.curves[c][k]) * (v - result.curves[c][k]);
      result.spread[c][k] = std::sqrt(sq / std::max<size_t>(vals.size(), 1));
    }
  }
  double strideTime = mean(durations);
  result.scalars.speed = speed;
  result.scalars.froude = (speed * speed) / (kG * L);
  result.scalars.cadence = 120 / strideTime;
  result.scalars.strideLength = (speed * strideTime) / L;
  result.scalars.stance = mean(stance);
  result.scalars.doubleSupport = mean(doubleSupport);
  result.scalars.stepWidth = mean(widths);
  result.scalars.armPeak = mean(armPeak);
  result.scalars.toeClearance = mean(clearance);
  result.cycles = static_cast<int>(cycles.size());
  return result;
}

std::vector<std::pair<double, double>> straightStretches(const LandmarkSeries& series, double maxTurn,
                                                         double minLength, double trim) {
  double dt = series.dt;
  const auto& frames = series.frames;
  int n = static_cast<int>(frames.size());
  int w = static_cast<int>(std::round(0.5 / dt));
  std::vector<double> heading(n), speed(n);
  for (int i = 0; i < n; ++i) {
    const Vec3& a = frames[std::max(0, i - w)].pelvis;
    const Vec3& b = frames[std::min(n - 1, i + w)].pelvis;
    Vec3 v = horizontal(b - a);
    heading[i] = std::atan2(v.x, v.z);
    speed[i] = v.length() / ((std::min(n - 1, i + w) - std::max(0, i - w)) * dt);
  }
  std::vector<std::pair<double, double>> stretches;
  int start = -1;
  for (int i = w; i <= n - w; ++i) {
    double turn = i < n - w
                      ? std::abs(std::atan2(std::sin(heading[i + w] - heading[i - w]),
                                            std::cos(heading[i + w] - heading[i - w]))) /
                            (2 * w * dt)
                      : std::numeric_limits<double>::infinity();
    bool ok = speed[i] > 0.4 && turn * kDegrees < maxTurn;
    if (ok && start < 0) start = i;
    if (!ok && start >= 0) {
      double from = start * dt + trim;
      double to = i * dt - trim;
      if (to - from >= minLength) stretches.push_back({from, to});
      start = -1;
    }
  }
  return stretches;
}

}  // namespace loco::test
