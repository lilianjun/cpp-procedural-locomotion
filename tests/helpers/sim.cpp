// Port of tests/helpers/sim.ts.
#include "helpers/sim.h"

#include <algorithm>
#include <cmath>

#include "helpers/node_utils.h"
#include "helpers/skeleton_loader.h"
#include "loco/rig/rig_mapper.h"

namespace loco::test {

void normalizeModel(Node* model, const HumanRigMapping& mapping) {
  model->updateWorldMatrix(true, true);
  RigMappingResult mapped = mapHumanRig(model, mapping);
  // The test model maps cleanly; a mapping failure here means the test
  // setup is broken, not the character.
  if (!mapped.rig) return;
  HumanRig& rig = *mapped.rig;
  Vec3 forward;
  estimateForward(rig, (rig.left.toe && rig.right.toe) ? "toes" : "lateral", forward);
  Quat turn;
  turn.setFromAxisAngle(Vec3(0, 1, 0), M_PI - std::atan2(forward.x, forward.z));
  double k = kReferenceLegLength / measureLegLength(rig);
  for (auto& child : model->children) {
    child->position.applyQuaternion(turn).multiplyScalar(k);
    child->quaternion.premultiply(turn);
    child->scale.multiplyScalar(k);
  }
  model->updateWorldMatrix(true, true);
}

World createWorld(const WorldOptions& options) {
  World world;
  world.scene = std::make_unique<Node>();
  world.terrain = std::make_unique<Terrain>(options.terrain);
  world.terrain->setScale(options.terrainScale);
  // TS createTerrain('bumpy') always includes the step/rock props.
  if (options.terrain == TerrainKind::kBumpy) addBumpyProps(*world.terrain);
  if (options.buildTerrain) options.buildTerrain(*world.terrain);
  // (TS also adds the terrain to the scene; here the Terrain is analytic
  // and lives in the World, not in the node tree.)

  std::unique_ptr<Node> model = loadSkeleton();
  if (options.prepare) options.prepare(model.get());
  normalizeModel(model.get(), options.mapping.value_or(mixamoMapping));
  model->scale.multiplyScalar(options.modelScale);
  world.model = model.get();
  if (options.place) {
    options.place(model, world.scene.get());
    if (model) world.scene->add(std::move(model));
  } else {
    world.scene->add(std::move(model));
  }
  world.scene->updateWorldMatrix(true, true);

  ProceduralHumanOptions humanOptions = options.human;
  humanOptions.model = world.model;
  humanOptions.mapping = options.mapping.value_or(mixamoMapping);
  // A ground detector set in the human options wins (e.g. to walk the
  // same terrain with the mesh detector vs the raycast one); otherwise
  // the Terrain itself is the ground.
  if (!humanOptions.ground) humanOptions.ground = world.terrain.get();
  world.human = createProceduralHuman(humanOptions);
  auto toeY = [&](Side side) {
    Node* toe = world.human->rig.leg(side).toe;
    if (!toe) return 0.0;
    Vec3 p;
    toe->getWorldPosition(p);
    return p.y - world.human->position().y;
  };
  world.restToeHeight = {toeY(Side::kLeft), toeY(Side::kRight)};
  return world;
}

Recorder::Recorder(World& world)
    : human_(world.human.get()), terrain_(world.terrain.get()), restToeHeight_(world.restToeHeight),
      lastMode_(world.human->gaitMode()) {
  const auto& feet = human_->locomotion.feet;
  previousPhase_ = {feet[0].phase, feet[1].phase};
  lastPlanted_ = {feet[0].planted, feet[1].planted};
}

double Recorder::toeHeight(Side side) {
  Node* toe = human_->rig.leg(side).toe;
  if (!toe) return 0;
  Vec3 v;
  toe->getWorldPosition(v);
  double y = v.y;
  v.y += 1;
  GroundHit hit = createGroundHit();
  return terrain_->castDown(v, 3, hit) ? y - hit.point.y : std::numeric_limits<double>::infinity();
}

void Recorder::sample(double time) {
  ProceduralHuman& h = *human_;
  LocomotionController& loco = h.locomotion;
  double L = h.legLength;
  frames++;
  maxSpeed = std::max(maxSpeed, h.speed());

  for (Side side : kSides) {
    int i = sideIndex(side);
    FootTarget& foot = loco.feet[i];
    if (foot.phase == FootPhase::kSwing && previousPhase_[i] != FootPhase::kSwing && !h.airborne()) {
      liftoffs += side == Side::kLeft ? 'L' : 'R';
      if (time >= markTime) liftoffsAfterMark++;
    }
    if (foot.phase != FootPhase::kSwing && previousPhase_[i] != FootPhase::kSwing) {
      slip = std::max(slip, foot.planted.distanceTo(lastPlanted_[i]));
    }
    if (foot.phase != FootPhase::kSwing) {
      lastPlanted_[i] = foot.planted;
      stanceIK = std::max(stanceIK, loco.ikError(side));
    } else if (!h.airborne()) {
      toeClearance = std::min(toeClearance, toeHeight(side) - restToeHeight_[i]);
    }
    previousPhase_[i] = foot.phase;

    if (lastFoot_[i]) {
      Vec3 velocity = foot.position - *lastFoot_[i];
      if (lastFootV_[i] && !h.airborne() && h.jumpPhase() == JumpPhase::kGrounded) {
        footJerk = std::max(footJerk, velocity.distanceTo(*lastFootV_[i]));
      }
      lastFootV_[i] = velocity;
      *lastFoot_[i] = foot.position;
    } else {
      lastFoot_[i] = foot.position;
    }
  }

  hipDrop = std::min(hipDrop, loco.pelvis.offset / L);
  Vec3 hips;
  h.rig.hips->getWorldPosition(hips);
  double hipY = hips.y;
  if (!std::isfinite(hipY) || !std::isfinite(h.position().x) || !std::isfinite(h.position().z)) {
    finiteOK = false;
  }
  if (lastHipY_) {
    double v = hipY - *lastHipY_;
    if (lastHipV_ && !h.airborne() && h.jumpPhase() == JumpPhase::kGrounded) {
      hipJerk = std::max(hipJerk, std::abs(v - *lastHipV_));
    }
    lastHipV_ = v;
  }
  lastHipY_ = hipY;

  // After landing from a jump both feet are planted: either can take the
  // first step.
  if (h.jumpPhase() == JumpPhase::kLanding && lastJumpPhase_ != JumpPhase::kLanding) liftoffs += '|';
  lastJumpPhase_ = h.jumpPhase();

  if (h.gaitMode() != lastMode_) {
    if (h.gaitMode() == GaitMode::kIdle) idleTimes.push_back(time);
    lastMode_ = h.gaitMode();
  }
}

Recorder& simulate(World& world, double seconds, const std::vector<Step>& script,
                   const SimulateOptions& options) {
  ProceduralHuman& human = *world.human;
  // When the caller provides no recorder, keep one in a thread_local
  // holder for the call (the tests are single-threaded).
  static thread_local std::unique_ptr<Recorder> owned;
  Recorder* recorder = options.recorder;
  if (!recorder) {
    owned = std::make_unique<Recorder>(world);
    recorder = owned.get();
  }
  std::vector<Step> pending = script;
  std::stable_sort(pending.begin(), pending.end(), [](const Step& a, const Step& b) { return a.t < b.t; });
  double t = options.start;
  double end = t + seconds;
  while (t < end - 1e-9) {
    while (!pending.empty() && pending[0].t <= t + 1e-9) {
      pending[0].action(human);
      pending.erase(pending.begin());
    }
    double dt = options.dt ? options.dt(t) : 1.0 / 60.0;
    human.update(dt);
    t += std::min(dt, 0.25);
    recorder->sample(t);
    if (options.onFrame) options.onFrame(t);
  }
  return *recorder;
}

double angleDiff(double a, double b) { return std::atan2(std::sin(a - b), std::cos(a - b)); }

double horizontalDistance(const Vec3& a, const Vec3& b) { return std::hypot(a.x - b.x, a.z - b.z); }

Recorder& simulateAtSpeed(World& world, double seconds, double speed, const SimulateOptions& options) {
  return simulate(world, seconds, {{0, [speed](ProceduralHuman& h) { h.setTargetSpeed(speed); }}}, options);
}

}  // namespace loco::test
