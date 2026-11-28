// Port of tests/pelvis.test.ts.
#include <algorithm>
#include <cmath>
#include <vector>

#include "helpers/sim.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const double kDeg180 = 180.0 / M_PI;

struct PelvisRecord {
  std::vector<double> roll;
  std::vector<double> yaw;
  std::vector<double> phase;
};

// Pelvis drop and turn (degrees) frame by frame walking at `speed`, and
// the left foot's phase.
PelvisRecord record(double speed) {
  WorldOptions options;
  options.human.config.emplace_back("variation", 0.0);
  World world = createWorld(options);
  LocomotionController& loco = world.human->locomotion;
  simulate(world, 3, {{0, [speed](ProceduralHuman& h) { h.setTargetSpeed(speed); }}});
  PelvisRecord out;
  SimulateOptions opts;
  opts.start = 3;
  opts.onFrame = [&](double) {
    out.roll.push_back(loco.pelvis.angles.roll * kDeg180);
    out.yaw.push_back(loco.pelvis.angles.yaw * kDeg180);
    out.phase.push_back(loco.gait.footPhase(Side::kLeft));
  };
  simulate(world, 3, {}, opts);
  return out;
}

// Frames in which the signal is practically still (less than 0.3 % of its
// range per frame).
int stillFrames(const std::vector<double>& a) {
  double range = *std::max_element(a.begin(), a.end()) - *std::min_element(a.begin(), a.end());
  int count = 0;
  for (size_t i = 1; i < a.size(); ++i) {
    if (std::abs(a[i] - a[i - 1]) < range * 0.003) count++;
  }
  return count;
}
}  // namespace

LOCO_TEST(ts_pelvis_roll_is_continuous_wave) {
  for (double speed : {0.5, 1.0}) {
    PelvisRecord rec = record(speed);
    // Before: still ~80 % of the time (143 of 179 frames) and changing
    // abruptly.
    LOCO_CHECK(stillFrames(rec.roll) < 25);
    LOCO_CHECK(*std::max_element(rec.roll.begin(), rec.roll.end()) -
                   *std::min_element(rec.roll.begin(), rec.roll.end()) >
               5);
  }
}

LOCO_TEST(ts_pelvis_roll_peak_timing) {
  PelvisRecord rec = record(1);
  double best = -std::numeric_limits<double>::infinity();
  double at = 0;
  for (size_t i = 0; i < rec.roll.size(); ++i) {
    if (rec.roll[i] > best) {
      best = rec.roll[i];
      at = rec.phase[i];
    }
  }
  LOCO_CHECK(at > 0.12 && at < 0.3);
}

LOCO_TEST(ts_pelvis_yaw_is_continuous) {
  PelvisRecord rec = record(1);
  LOCO_CHECK(stillFrames(rec.yaw) < 25);
}
