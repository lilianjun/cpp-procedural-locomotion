// Port of tests/turns.test.ts.
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <vector>

#include "helpers/human_landmarks.h"
#include "helpers/sim.h"
#include "helpers/turn_analysis.h"
#include "loco/config.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const Vec3 kUp(0, 1, 0);

struct GaitSummary {
  double slip = 0;
  double stanceIK = 0;
  double footJerk = 0;
  bool alternates = false;
};

GaitSummary summarize(const Recorder& r) { return {r.slip, r.stanceIK, r.footJerk, r.alternates()}; }

struct TurnResult {
  GaitSummary r;
  World world;
  // Minimum speed while turning (m/s).
  double minSpeed = 0;
  // Seconds until within 2 deg of the requested heading.
  double aligned = -1;
  // Highest steps per second between two consecutive steps while turning.
  double maxCadence = 0;
  // Maximum leg twist (rad): turn of the body vs a planted foot, over the turn.
  double twist = 0;
  // The most a flat planted foot's toe moves in one frame (m): pivoting, it stays put.
  double toeSlide = 0;
};

// Walks at `speed` and asks to turn `angle` degrees with the heading (like
// a controller or the keyboard).
TurnResult turnWhileWalking(double angle, double speed = 1, ConfigPatch extraConfig = {}) {
  WorldOptions options;
  options.human.config.emplace_back("variation", 0.0);
  for (auto& entry : extraConfig) options.human.config.push_back(entry);
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  LocomotionController& loco = human.locomotion;
  simulate(world, 3, {{0, [speed](ProceduralHuman& h) { h.setTargetSpeed(speed); }}});

  // Twist measured on the skeleton: heading ankle -> toe of each foot vs
  // the body's, minus what it is walking straight (at rest the feet do not
  // point exactly forward).
  auto toePosition = [&](Side side) {
    Vec3 p;
    human.rig.leg(side).toe->getWorldPosition(p);
    return p;
  };
  auto yawOf = [](const Vec3& v) { return std::atan2(v.x, v.z); };
  auto footYaw = [&](Side side) {
    Vec3 foot;
    human.rig.leg(side).foot->getWorldPosition(foot);
    return yawOf(toePosition(side) - foot);
  };
  auto legTwist = [&](Side side) { return angleDiff(yawOf(loco.body.state.forward), footYaw(side)); };
  std::array<double, 2> straight{legTwist(Side::kLeft), legTwist(Side::kRight)};
  std::array<Vec3, 2> lastToe;
  double toeSlide = 0;

  double now = 0;
  double aligned = -1;
  double minSpeed = std::numeric_limits<double>::infinity();
  double twist = 0;
  std::vector<double> steps;
  auto unsub = human.onFootstep([&](const FootstepEvent&) {
    if (aligned < 0) steps.push_back(now);
  });
  SimulateOptions opts;
  opts.start = 3;
  opts.onFrame = [&](double t) {
    now = t;
    if (aligned >= 0) return;
    minSpeed = std::min(minSpeed, human.speed());
    for (Side side : kSides) {
      int i = sideIndex(side);
      FootPhase phase = loco.feet[i].phase;
      if (phase != FootPhase::kSwing) {
        twist = std::max(twist, std::abs(angleDiff(legTwist(side), straight[i])));
      }
      Vec3 toe = toePosition(side);
      if (phase == FootPhase::kPlanted && lastToe[i].lengthSq() > 0) {
        toeSlide = std::max(toeSlide, std::hypot(toe.x - lastToe[i].x, toe.z - lastToe[i].z));
      }
      if (phase == FootPhase::kPlanted) lastToe[i] = toe;
      else lastToe[i].set(0, 0, 0);
    }
    if (t > 3.05 && std::abs(angleDiff(human.heading(), human.targetHeading())) < 2 * kDeg) aligned = t - 3;
  };
  Recorder r = simulate(world, 6,
                         {{3, [angle](ProceduralHuman& h) { h.setTargetHeading(h.heading() + angle * kDeg); }}}, opts);
  std::vector<double> intervals;
  for (size_t i = 1; i < steps.size(); ++i) intervals.push_back(steps[i] - steps[i - 1]);
  double maxCadence = intervals.empty() ? 0 : 1.0 / *std::min_element(intervals.begin(), intervals.end());
  (void)unsub;
  TurnResult result;
  result.r = summarize(r);
  result.world = std::move(world);
  result.minSpeed = minSpeed;
  result.aligned = aligned;
  result.maxCadence = maxCadence;
  result.twist = twist;
  result.toeSlide = toeSlide;
  return result;
}

const TurnResult& turn(double angle) {
  static std::map<double, TurnResult> cache;
  auto it = cache.find(angle);
  if (it == cache.end()) it = cache.emplace(angle, turnWhileWalking(angle)).first;
  return it->second;
}

struct ClickResult {
  GaitSummary r;
  World world;
  Vec3 target;
  double arrived = -1;
  double minSpeed = 0;
  LandmarkSeries series;
  double knees = 0;
  double shortestTurnStep = 0;
  double error = 0;
};

// Walks straight at 1 m/s and clicks on a point `angle` degrees away and
// `distance` m away.
ClickResult clickWhileWalking(double angle, double distance) {
  WorldOptions options;
  options.human.config.emplace_back("variation", 0.0);
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  simulate(world, 3, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}});
  Vec3 forward = human.locomotion.body.state.forward;
  forward.applyAxisAngle(kUp, angle * kDeg);
  Vec3 target = human.position() + forward * distance;
  double arrived = -1;
  double minSpeed = std::numeric_limits<double>::infinity();
  double now = 0;
  auto unsubArrive = human.onArrive([&](const ArriveEvent&) {
    if (arrived < 0) arrived = now - 3;
  });
  std::vector<Landmarks> frames;
  // How far each foot moves per step while turning (if it barely moves, the
  // steps tread on each other) and the minimum distance between the knees.
  std::array<std::optional<Vec3>, 2> lastLanding;
  double shortestTurnStep = std::numeric_limits<double>::infinity();
  auto unsubStep = human.onFootstep([&](const FootstepEvent& e) {
    const std::optional<Vec3>& before = lastLanding[sideIndex(e.side)];
    bool turning = std::abs(angleDiff(human.locomotion.body.targetHeading, human.heading())) > 20 * kDeg;
    if (before && now > 3 && turning) {
      shortestTurnStep = std::min(shortestTurnStep, horizontalDistance(*before, e.position));
    }
    lastLanding[sideIndex(e.side)] = e.position;
  });
  double knees = std::numeric_limits<double>::infinity();
  SimulateOptions opts;
  opts.start = 3;
  opts.onFrame = [&](double t) {
    now = t;
    frames.push_back(humanLandmarks(human));
    const Landmarks& last = frames.back();
    knees = std::min(knees, horizontalDistance(last.knee[0], last.knee[1]));
    // Until it gets close to the target (then it brakes to stop on it).
    if (horizontalDistance(human.position(), target) > 0.7 && arrived < 0) {
      minSpeed = std::min(minSpeed, human.speed());
    }
  };
  Recorder r = simulate(world, 9, {{3, [target](ProceduralHuman& h) { h.moveTo(target); }}}, opts);
  LandmarkSeries series;
  series.dt = 1.0 / 60;
  series.legLength = human.legLength;
  series.rest = frames[0];
  series.frames = frames;
  ClickResult result;
  result.r = summarize(r);
  result.world = std::move(world);
  result.target = target;
  result.arrived = arrived;
  result.minSpeed = minSpeed;
  result.series = series;
  result.knees = knees;
  result.shortestTurnStep = shortestTurnStep;
  result.error = horizontalDistance(result.world.human->position(), target);
  (void)unsubArrive;
  (void)unsubStep;
  return result;
}
}  // namespace

LOCO_TEST(ts_turns_slowdown_by_angle) {
  std::array<double, 4> speeds{turn(15).minSpeed, turn(45).minSpeed, turn(90).minSpeed, turn(180).minSpeed};
  LOCO_CHECK(speeds[0] > 0.99 && speeds[1] > 0.95);
  LOCO_CHECK(speeds[2] < speeds[1] - 0.05 && speeds[2] > 0.75);
  double slowest = 1 - defaultConfig().turnSlowdown;
  LOCO_CHECK(speeds[3] < speeds[2] - 0.15 && std::abs(speeds[3] - slowest) < 0.06);
}

LOCO_TEST(ts_turns_180_keeps_walking) {
  const TurnResult& t = turn(180);
  LOCO_CHECK(t.minSpeed > 0.4);
  LOCO_CHECK(t.aligned > 2.5 && t.aligned < 3.6);
  LOCO_CHECK(std::abs(t.world.human->speed() - 1) < 0.05);
  LOCO_CHECK(t.r.slip < 1e-6);
  LOCO_CHECK(t.r.stanceIK < 0.001);
  LOCO_CHECK(t.r.alternates);
}

LOCO_TEST(ts_turns_no_faster_cadence) {
  for (double angle : {45.0, 90.0, 180.0}) {
    LOCO_CHECK(turn(angle).maxCadence < defaultConfig().stepFrequency * 1.1);
  }
}

LOCO_TEST(ts_turns_feet_follow) {
  // Each foot lands facing the heading at mid-stance (the leg twists half
  // each way, ~= +/-18 deg), and the one already planted when the turn
  // starts pivots on its toe (before, the leg reached ~= 35 deg).
  for (double angle : {45.0, 90.0, 180.0}) {
    LOCO_CHECK(turn(angle).twist < 23 * kDeg);
  }
}

LOCO_TEST(ts_turns_no_toe_slide) {
  for (double angle : {90.0, 180.0}) {
    const TurnResult& t = turn(angle);
    LOCO_CHECK(t.toeSlide < 0.001);
    LOCO_CHECK(t.r.footJerk < 0.025);
  }
}

LOCO_TEST(ts_turns_no_slowdown_config) {
  TurnResult t = turnWhileWalking(180, 1, {{"turnSlowdown", 0.0}});
  LOCO_CHECK(t.minSpeed > 0.999);
}

LOCO_TEST(ts_turns_click_90) {
  ClickResult c = clickWhileWalking(90, 4);
  LOCO_CHECK(c.minSpeed > 0.75);
  LOCO_CHECK(c.arrived > 0 && c.error < 0.1);
  LOCO_CHECK(c.world.human->gaitMode() == GaitMode::kIdle);
  LOCO_CHECK(c.r.slip < 1e-6);
  LOCO_CHECK(c.r.stanceIK < 0.001);
  LOCO_CHECK(c.r.alternates);
}

LOCO_TEST(ts_turns_click_135) {
  ClickResult c = clickWhileWalking(135, 3);
  std::vector<Turn> turns = analyzeTurns(c.series, 100);
  LOCO_CHECK(turns.size() == 1);
  if (!turns.empty()) {
    LOCO_CHECK(turns[0].steps <= 3 && turns[0].stepTurn > 80);
    LOCO_CHECK(turns[0].duration < 1.5);
    LOCO_CHECK(turns[0].lateral < 0.6);
  }
  LOCO_CHECK(c.shortestTurnStep > 0.25);
  LOCO_CHECK(c.knees > 0.1);
  LOCO_CHECK(c.arrived > 0 && c.error < 0.1);
  LOCO_CHECK(c.world.human->gaitMode() == GaitMode::kIdle);
  LOCO_CHECK(c.r.slip < 1e-6);
  LOCO_CHECK(c.r.stanceIK < 0.001);
  LOCO_CHECK(c.r.alternates);
}

LOCO_TEST(ts_turns_click_180) {
  ClickResult c = clickWhileWalking(180, 3);
  std::vector<Turn> turns = analyzeTurns(c.series, 100);
  LOCO_CHECK(turns.size() == 1);
  if (!turns.empty()) {
    LOCO_CHECK(turns[0].steps <= 3 && turns[0].stepTurn > 80);
    LOCO_CHECK(turns[0].duration < 1.5);
    LOCO_CHECK(turns[0].lateral < 0.6);
  }
  LOCO_CHECK(c.shortestTurnStep > 0.25);
  LOCO_CHECK(c.knees > 0.1);
  LOCO_CHECK(c.arrived > 0 && c.error < 0.1);
  LOCO_CHECK(c.world.human->gaitMode() == GaitMode::kIdle);
  LOCO_CHECK(c.r.slip < 1e-6);
  LOCO_CHECK(c.r.stanceIK < 0.001);
  LOCO_CHECK(c.r.alternates);
}

LOCO_TEST(ts_turns_first_step_shortens) {
  // In CMU the first step of the turn measures 0.68-0.95 times the arriving
  // stride. Before it was a whole stride: the landing was decided at
  // liftoff, without knowing it was going to brake.
  WorldOptions options;
  options.human.config.emplace_back("variation", 0.0);
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  simulate(world, 3, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1.4); }}});
  std::array<Vec3, 2> last{human.locomotion.feet[0].planted, human.locomotion.feet[1].planted};
  std::array<double, 2> before{0, 0};
  std::vector<double> lengths;
  auto unsub = human.onFootstep([&](const FootstepEvent& e) {
    lengths.push_back(horizontalDistance(e.position, last[sideIndex(e.side)]));
    last[sideIndex(e.side)] = e.position;
  });
  // The normal stride of each foot, just before (the last two steps at 1.4 m/s).
  simulate(world, 1.4, {}, withStart(3));
  before[0] = lengths[lengths.size() - 2];
  before[1] = lengths[lengths.size() - 1];
  // The order, just after a foot lifted (the case that used to land with a whole stride).
  double t = 4.4;
  auto justLifted = [&]() {
    for (Side side : kSides) {
      const FootTarget& f = human.locomotion.feet[sideIndex(side)];
      if (f.phase == FootPhase::kSwing && f.swing.t < 0.15) return true;
    }
    return false;
  };
  while (!justLifted()) {
    SimulateOptions opts;
    opts.start = t;
    opts.dt = [](double) { return 1.0 / 60; };
    opts.onFrame = [&](double now) { t = now; };
    simulate(world, 1.0 / 60, {}, opts);
  }
  lengths.clear();
  Vec3 target = human.position() + human.locomotion.body.state.forward * -4;
  simulate(world, 1, {{t, [target](ProceduralHuman& h) { h.moveTo(target); }}}, withStart(t));
  double stride = std::max(before[0], before[1]);
  LOCO_CHECK(!lengths.empty());
  if (!lengths.empty()) LOCO_CHECK(lengths[0] < 0.88 * stride);
  (void)unsub;
}

LOCO_TEST(ts_turns_exit_accelerates_in_steps) {
  // From still, target 4 m behind. Before, when the turn finished it went
  // straight to cruise speed: the foot that had pivoted stayed behind
  // (0.7 legs) and the next step measured 1.88 legs (walking normally,
  // 1.58-1.68).
  WorldOptions options;
  options.human.config.emplace_back("variation", 0.0);
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  std::array<Vec3, 2> last{human.locomotion.feet[0].planted, human.locomotion.feet[1].planted};
  double longest = 0;
  auto unsub = human.onFootstep([&](const FootstepEvent& e) {
    longest = std::max(longest, horizontalDistance(e.position, last[sideIndex(e.side)]) / human.legLength);
    last[sideIndex(e.side)] = e.position;
  });
  simulate(world, 5, {{0.5, [](ProceduralHuman& h) { h.moveTo(Vec3(0, 0, 4)); }}});
  LOCO_CHECK(longest < 1.75);
  (void)unsub;
}

LOCO_TEST(ts_turns_swing_reach) {
  // When turning, the airborne foot does not go far from the hip (the leg
  // does not stretch sideways).
  struct Worst {
    double reach = 0;
    std::string label;
  };
  Worst worst;
  for (bool walking : {true, false}) {
    for (double angle : {125.0, 140.0, 155.0, 170.0, -125.0, -140.0, -155.0, -170.0}) {
      WorldOptions options;
      options.human.config.emplace_back("variation", 0.0);
      World world = createWorld(options);
      ProceduralHuman& human = *world.human;
      LocomotionController& loco = human.locomotion;
      double start = walking ? 3 : 0;
      if (walking) simulate(world, 3, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1.4); }}});
      Vec3 forward = loco.body.state.forward;
      forward.applyAxisAngle(kUp, angle * kDeg);
      Vec3 target = human.position() + forward * 4;
      SimulateOptions opts;
      opts.start = start;
      opts.onFrame = [&](double) {
        for (Side side : kSides) {
          if (loco.feet[sideIndex(side)].phase != FootPhase::kSwing) continue;
          Vec3 hip;
          human.rig.leg(side).thigh->getWorldPosition(hip);
          double reach = horizontalDistance(hip, loco.feet[sideIndex(side)].position) / human.legLength;
          if (reach > worst.reach) {
            worst.reach = reach;
            worst.label = std::string(walking ? "walking" : "standing") + ", " + std::to_string(angle) + " deg";
          }
        }
      };
      simulate(world, 3, {{start, [target](ProceduralHuman& h) { h.moveTo(target); }}}, opts);
    }
  }
  LOCO_CHECK(worst.reach < 0.7);
}

LOCO_TEST(ts_turns_close_behind) {
  ClickResult c = clickWhileWalking(180, 1.2);
  LOCO_CHECK(c.arrived > 0 && c.arrived < 5);
  LOCO_CHECK(c.error < 0.1);
  LOCO_CHECK(c.r.slip < 1e-6);
  LOCO_CHECK(c.r.stanceIK < 0.001);
  LOCO_CHECK(c.r.alternates);
}
