// Port of tests/body.test.ts.
#include <algorithm>
#include <cmath>
#include <vector>

#include "helpers/sim.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// Speed frame by frame starting up to 1.5 m/s and back to a stop.
std::vector<double> speedProfile(double speedEasing) {
  WorldOptions options;
  options.human.config.emplace_back("speedEasing", speedEasing);
  World world = createWorld(options);
  std::vector<double> speeds;
  SimulateOptions opts;
  opts.onFrame = [&](double) { speeds.push_back(world.human->speed()); };
  simulate(world, 6,
           {{0.2, [](ProceduralHuman& h) { h.setTargetSpeed(1.5); }},
            {3, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}},
           opts);
  return speeds;
}

// Maximum change of the acceleration (m/s^3).
double maxJerk(const std::vector<double>& speeds) {
  std::vector<double> acceleration;
  for (size_t i = 1; i < speeds.size(); ++i) acceleration.push_back((speeds[i] - speeds[i - 1]) * 60);
  double max = 0;
  for (size_t i = 1; i < acceleration.size(); ++i) {
    max = std::max(max, std::abs(acceleration[i] - acceleration[i - 1]) * 60);
  }
  return max;
}
}  // namespace

LOCO_TEST(ts_body_speed_easing_s_curve) {
  // Without smoothing the acceleration switched on and off abruptly
  // (150 m/s^3).
  LOCO_CHECK(maxJerk(speedProfile(0)) > 100);
  std::vector<double> eased = speedProfile(0.35);
  LOCO_CHECK(maxJerk(eased) < 20);
  // It reaches the requested speed and stops completely.
  LOCO_CHECK(std::abs(*std::max_element(eased.begin(), eased.end()) - 1.5) < 1e-9 && eased.back() == 0);
}

LOCO_TEST(ts_body_stopping_distance) {
  World world = createWorld();
  simulate(world, 3, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(2); }}});
  double predicted = world.human->locomotion.body.stoppingDistance();
  Vec3 start = world.human->position();
  simulate(world, 3, {{3, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}}, withStart(3));
  double actual = world.human->position().distanceTo(start);
  // The body advances each frame with the speed at the end of the frame: it
  // covers ~= v*dt/2 less than the continuous curve (~= 2 cm at 60 fps),
  // within the arrival tolerance.
  LOCO_CHECK(std::abs(actual - predicted) < 0.03);
}
