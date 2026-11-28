// Port of tests/helpers/sim.ts: the test World, the Recorder metrics and
// simulate(). The Recorder's sampling and metric algorithms match TS
// exactly (same fields, same update order, same thresholds).
//
// Adaptation: the ground detector is the Terrain itself (a
// StaticGroundDetector over the analytic heightfield); TS uses a
// RaycastGroundDetector over the THREE terrain meshes. For the toe
// heights the Recorder samples (toes above the ground) both agree.
#pragma once

#include <array>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

#include "helpers/terrains.h"
#include "loco/config.h"
#include "loco/math.h"
#include "loco/procedural_human.h"
#include "loco/rig/human_rig.h"
#include "loco/rig/presets/mixamo.h"
#include "loco/rig/presets/rigify.h"

namespace loco::test {

inline constexpr double kDeg = M_PI / 180.0;

// The two sides, in TS order ('left', 'right').
inline constexpr std::array<Side, 2> kSides = {Side::kLeft, Side::kRight};
// (sideIndex is loco::sideIndex, from loco/rig/human_rig.h.)

// Turns the loaded model so it faces -Z and scales it so its leg length
// is REFERENCE_LEG_LENGTH (bodyScale 1), transforming only the model's
// children (not the root), as in TS.
void normalizeModel(Node* model, const HumanRigMapping& mapping = mixamoMapping);

struct WorldOptions {
  // Changes the freshly loaded skeleton before normalizing it (e.g. its
  // proportions).
  std::function<void(Node*)> prepare;
  // Mapping to use instead of the test model's (e.g. with bones added in
  // `prepare`).
  std::optional<HumanRigMapping> mapping;
  TerrainKind terrain = TerrainKind::kFlat;
  // Adds things to the terrain before the character (and its ground
  // detector) is created.
  std::function<void(Terrain&)> buildTerrain;
  // Uniform scale of the terrain (similarity tests).
  double terrainScale = 1;
  // Uniform scale of the model.
  double modelScale = 1;
  // Places the model in the scene (default: direct child of the scene at
  // the origin). Receives the model by unique_ptr reference so it can be
  // moved under another node (e.g. a transformed group); if the callback
  // leaves it unmoved, createWorld adds it to the scene.
  std::function<void(std::unique_ptr<Node>& model, Node* scene)> place;
  // Character options (config, bodyScale, ...).
  ProceduralHumanOptions human;
};

struct World {
  std::unique_ptr<Node> scene;
  std::unique_ptr<Terrain> terrain;
  Node* model = nullptr;  // owned by `scene`
  std::unique_ptr<ProceduralHuman> human;
  // Rest height of the toe above the sole (m), per foot.
  std::array<double, 2> restToeHeight{{0, 0}};
};

World createWorld(const WorldOptions& options = {});

// A script step: from `t` seconds on, run once.
struct Step {
  double t;
  std::function<void(ProceduralHuman&)> action;
};

// Metrics of a simulation. Lengths in metres unless noted. Body-relative
// measures are divided by the leg length.
class Recorder {
 public:
  // Maximum displacement of a planted foot between two frames (must not
  // slide).
  double slip = 0;
  // Maximum IK error on a planted leg.
  double stanceIK = 0;
  // Minimum toe clearance above the ground while airborne (relative to
  // rest).
  double toeClearance = std::numeric_limits<double>::infinity();
  // Minimum vertical displacement of the hips / leg length (negative =
  // down).
  double hipDrop = 0;
  // Maximum abrupt change of the hips' vertical velocity (m/frame per
  // frame), outside the air.
  double hipJerk = 0;
  // Maximum abrupt change of a foot's velocity (m/frame per frame), outside
  // the air.
  double footJerk = 0;
  // Liftoffs in order: "LRLR..." ("|" = landing of a jump; jump liftoffs
  // don't count).
  std::string liftoffs;
  // Times at which the gait enters idle.
  std::vector<double> idleTimes;
  double maxSpeed = 0;
  // Steps (liftoffs) after `markTime`.
  int liftoffsAfterMark = 0;
  double markTime = std::numeric_limits<double>::infinity();
  int frames = 0;
  bool finiteOK = true;

  explicit Recorder(World& world);

  // Height of the toe above the ground below it (m).
  double toeHeight(Side side);

  void sample(double time);

  // Do the feet alternate in every step?
  bool alternates() const {
    return liftoffs.find("LL") == std::string::npos && liftoffs.find("RR") == std::string::npos;
  }

 private:
  ProceduralHuman* human_;
  Terrain* terrain_;
  std::array<FootPhase, 2> previousPhase_;
  std::array<Vec3, 2> lastPlanted_;
  std::array<double, 2> restToeHeight_;
  std::array<std::optional<Vec3>, 2> lastFoot_;
  std::array<std::optional<Vec3>, 2> lastFootV_;
  std::optional<double> lastHipY_;
  std::optional<double> lastHipV_;
  GaitMode lastMode_;
  JumpPhase lastJumpPhase_ = JumpPhase::kGrounded;
};

struct SimulateOptions {
  // Fixed dt, or a function of t (TS: number | ((t) => number)).
  std::function<double(double)> dt;
  Recorder* recorder = nullptr;
  double start = 0;
  std::function<void(double)> onFrame;
};

// Convenience: options with only `start` set (to chain simulations on the
// same character).
inline SimulateOptions withStart(double start) {
  SimulateOptions o;
  o.start = start;
  return o;
}

// Simulates `seconds` seconds at a fixed dt, running the script. Returns
// the Recorder. `start`: initial time (to chain simulations on the same
// character).
Recorder& simulate(World& world, double seconds, const std::vector<Step>& script = {},
                   const SimulateOptions& options = {});

// Difference between two angles (rad), in (-PI, PI].
double angleDiff(double a, double b);

// Horizontal distance between two points (m).
double horizontalDistance(const Vec3& a, const Vec3& b);

// Shorthand: run `fn` for `seconds` with the human at `speed` (the most
// common script shape in the tests).
Recorder& simulateAtSpeed(World& world, double seconds, double speed,
                          const SimulateOptions& options = {});

}  // namespace loco::test
