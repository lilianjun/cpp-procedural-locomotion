// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/ProceduralHuman.ts.
#include "loco/procedural_human.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "loco/presets.h"
#include "loco/rig/check_model.h"
#include "loco/rig/rig_mapper.h"

namespace loco {
namespace {

// Stuck this long (s) on the route of a `moveTo`, it plans it again; at most
// this many times.
constexpr double kStuckTime = 1;
constexpr int kMaxReplans = 3;

constexpr std::array<Side, 2> kSides{{Side::kLeft, Side::kRight}};

MoveToConfig pickMoveToConfig(const ProceduralHumanConfig& config) {
  MoveToConfig out;
  out.arriveRadius = config.arriveRadius;
  out.maxWalkTurnAngle = config.maxWalkTurnAngle;
  out.headingLockRadius = config.headingLockRadius;
  out.stopTolerance = config.stopTolerance;
  return out;
}

}  // namespace

std::unique_ptr<ProceduralHuman> ProceduralHuman::create(const ProceduralHumanOptions& options,
                                                         std::vector<std::string>* problems) {
  std::vector<std::string> local;
  std::optional<Prepared> prepared = prepare(options, local);
  if (!prepared.has_value()) {
    if (problems != nullptr) *problems = local;
    return nullptr;
  }
  return std::unique_ptr<ProceduralHuman>(new ProceduralHuman(std::move(*prepared)));
}

std::optional<ProceduralHuman::Prepared> ProceduralHuman::prepare(const ProceduralHumanOptions& options,
                                                                  std::vector<std::string>& problems) {
  problems.clear();
  if (options.model == nullptr) {
    problems.push_back("ProceduralHuman: \"model\" is required");
    return std::nullopt;
  }
  if (options.ground == nullptr) {
    problems.push_back("ProceduralHuman: \"ground\" is required");
    return std::nullopt;
  }
  ConfigPatch presetPatch;
  if (!options.preset.empty() && options.preset != "default") {
    auto it = stylePresets().find(options.preset);
    if (it == stylePresets().end()) {
      std::string available;
      for (const auto& [name, patch] : stylePresets()) {
        if (!available.empty()) available += ", ";
        available += name;
      }
      problems.push_back("unknown preset \"" + options.preset + "\" (available: " + available + ")");
      return std::nullopt;
    }
    presetPatch = it->second;
  }
  if (options.speedScale != "auto" && options.speedScale != "off") {
    problems.push_back("ProceduralHuman: \"speedScale\" must be 'auto' or 'off' (received: " +
                       options.speedScale + ")");
    return std::nullopt;
  }
  auto checkPositive = [&](const char* name, double value) {
    if (!(std::isfinite(value) && value > 0))
      problems.push_back(std::string("ProceduralHuman: \"") + name + "\" must be a number > 0");
  };
  checkPositive("maxTimeStep", options.maxTimeStep);
  checkPositive("maxFrameTime", options.maxFrameTime);
  if (options.bodyScale.has_value()) checkPositive("bodyScale", *options.bodyScale);
  if (!problems.empty()) return std::nullopt;

  ConfigPatch input = presetPatch;
  input.insert(input.end(), options.config.begin(), options.config.end());
  ProceduralHumanConfig resolved;
  if (!resolveConfig(input, resolved, problems)) return std::nullopt;

  RigMappingResult mapped = mapHumanRig(options.model, options.mapping);
  if (!mapped.rig.has_value() || !mapped.errors.empty()) {
    for (const std::string& error : mapped.errors) problems.push_back(error);
    if (problems.empty()) problems.push_back("ProceduralHuman: rig mapping failed");
    return std::nullopt;
  }

  Prepared prepared;
  prepared.rig = *mapped.rig;
  // From the mapping and the model (rest pose, scale, origin, proportions):
  // see checkModel.
  prepared.warnings = mapped.warnings;
  std::vector<std::string> modelWarnings = checkModel(prepared.rig, options.forward);
  prepared.warnings.insert(prepared.warnings.end(), modelWarnings.begin(), modelWarnings.end());
  prepared.mutableConfig = resolved;

  prepared.legLength = measureLegLength(prepared.rig);
  if (options.bodyScale.has_value()) {
    prepared.bodyScale = *options.bodyScale;
  } else {
    const double ratio = prepared.legLength / kReferenceLegLength;
    prepared.bodyScale = std::fabs(ratio - 1) < 1e-6 ? 1 : ratio;  // the reference one: exactly 1
  }
  prepared.geometric = options.speedScale == "auto";
  prepared.speedScale = prepared.geometric ? std::sqrt(prepared.bodyScale) : 1;
  prepared.clock = prepared.geometric ? prepared.speedScale / prepared.bodyScale : 1;
  prepared.scaledConfig = scaleConfig(prepared.mutableConfig, prepared.bodyScale, prepared.geometric);
  prepared.maxTimeStep = options.maxTimeStep;
  prepared.maxFrameTime = options.maxFrameTime;
  prepared.detector = options.ground;
  prepared.seed = options.seed;
  prepared.touchables = options.touchables;
  prepared.colliders = options.colliders;

  if (options.forward.has_value()) {
    prepared.forward = *options.forward;
    prepared.forward.setY(0).normalize();
  } else {
    estimateForward(prepared.rig, "toes", prepared.forward);
  }
  return prepared;
}

ProceduralHuman::ProceduralHuman(Prepared&& prepared)
    : mutableConfig_(prepared.mutableConfig),
      scaledConfig_(prepared.scaledConfig),
      config(mutableConfig_),
      effectiveConfig(scaledConfig_),
      bodyScale(prepared.bodyScale),
      speedScale(prepared.speedScale),
      legLength(prepared.legLength),
      rig(prepared.rig),
      warnings(prepared.warnings),
      locomotion(rig, prepared.forward, *prepared.detector, scaledConfig_, prepared.seed),
      navigation(locomotion, pickMoveToConfig(scaledConfig_)),
      pathPlanner_(
          *prepared.detector,
          [this]() -> const LocomotionConfig& { return locomotion.config; },
          [this]() {
            return std::max(locomotion.stairs.toeFront() + locomotion.stairs.heelBack(),
                            locomotion.colliders != nullptr ? locomotion.bodyRadius() : 0.0);
          },
          [this]() -> Colliders* { return locomotion.colliders; },
          [this]() { return locomotion.bodyHeight(); }),
      maxTimeStep_(prepared.maxTimeStep),
      maxFrameTime_(prepared.maxFrameTime),
      clock_(prepared.clock),
      geometric_(prepared.geometric) {
  if (prepared.touchables != nullptr) setTouchables(prepared.touchables);
  if (prepared.colliders != nullptr) setColliders(prepared.colliders);
  reset();
}

// ---------- Control ----------

double ProceduralHuman::targetSpeed() const { return locomotion.targetSpeed() * clock_; }

void ProceduralHuman::setTargetSpeed(double value) {
  navigation.cancel();
  locomotion.setTargetSpeed(value / clock_);
}

double ProceduralHuman::targetHeading() const { return locomotion.targetHeading(); }

void ProceduralHuman::setTargetHeading(double value) {
  navigation.cancel();
  locomotion.setTargetHeading(value);
}

double ProceduralHuman::targetCrouch() const { return locomotion.targetCrouch; }

void ProceduralHuman::setTargetCrouch(double value) {
  locomotion.targetCrouch = std::min(std::max(value, 0.0), 1.0);
}

void ProceduralHuman::moveTo(const Vec3& point, const MoveToOptions& options) {
  const bool run = options.run;
  const bool avoid = options.avoid;
  const BodyState& body = locomotion.body.state;
  Vec3& start = routeStart_;
  start.copy(body.position);
  if (std::isfinite(body.groundHeight)) start.y = body.groundHeight;
  startOnFeet(start, point);
  route_.clear();
  routeTarget_.copy(point);
  routeRun_ = run;
  stuckTime_ = 0;
  replans_ = avoid ? 0 : kMaxReplans;
  // In the air, it plans it on landing (for now, in a straight line): from
  // there, the ground under the root is the bottom of what it jumps, and the
  // route sent it there.
  planOnLanding_ = avoid && body.airborne;
  if (planOnLanding_) {
    navigation.setTarget(point, run);
    return;
  }
  const bool planned = avoid && pathPlanner_.plan(start, point, route_, routeNarrow_, run);
  if (planned && (route_.size() > 1 || (!routeNarrow_.empty() && routeNarrow_[0]))) {
    navigation.setTarget(route_.back(), run, route_, routeNarrow_, &pathPlanner_.arrival);
  } else {
    navigation.setTarget(route_.size() == 1 ? route_[0] : point, run);
  }
}

void ProceduralHuman::followPath(const std::vector<Vec3>& points, const FollowPathOptions& options) {
  if (points.empty()) return;
  planOnLanding_ = false;
  navigation.setTarget(points.back(), options.run, points);
}

void ProceduralHuman::startOnFeet(Vec3& start, const Vec3& target) {
  double lowest = std::numeric_limits<double>::infinity();
  std::optional<Side> best;
  double bestDistance = std::numeric_limits<double>::infinity();
  for (const Side side : kSides) {
    const FootTarget& foot = locomotion.feet[sideIndex(side)];
    if (foot.phase == FootPhase::kSwing) continue;
    lowest = std::min(lowest, foot.planted.y - locomotion.planner.placement(side).ankleHeight);
    const double distance = std::hypot(target.x - foot.planted.x, target.z - foot.planted.z);
    if (distance < bestDistance) {
      bestDistance = distance;
      best = side;
    }
  }
  if (!best.has_value() || !(lowest - start.y > locomotion.config.maxStepDown)) return;
  const Vec3& foot = locomotion.feet[sideIndex(*best)].planted;
  start.set(foot.x, foot.y - locomotion.planner.placement(*best).ankleHeight, foot.z);
}

void ProceduralHuman::replanIfStuck(double dt) {
  const bool stuck = navigation.active && !navigation.path.empty() && locomotion.targetSpeed() > 0.2 &&
                     locomotion.body.state.speed < 0.05;
  stuckTime_ = stuck ? stuckTime_ + dt : 0;
  if (stuckTime_ < kStuckTime || replans_ >= kMaxReplans) return;
  const int replans = replans_ + 1;
  moveTo(routeTarget_, MoveToOptions{routeRun_, true});
  replans_ = replans;
}

void ProceduralHuman::stop() {
  planOnLanding_ = false;
  navigation.cancel();
  locomotion.setTargetSpeed(0);
}

const std::vector<Collider>* ProceduralHuman::colliders() const {
  return colliderList_.has_value() ? &*colliderList_ : nullptr;
}

void ProceduralHuman::setColliders(const std::vector<Collider>* value) {
  colliderList_ = (value != nullptr && !value->empty()) ? std::optional<std::vector<Collider>>(*value)
                                                        : std::nullopt;
  collidersObj_ = colliderList_.has_value() ? std::make_unique<Colliders>(*colliderList_) : nullptr;
  locomotion.colliders = collidersObj_ != nullptr ? collidersObj_.get() : nullptr;
}

SurfaceDetector* ProceduralHuman::touchables() const { return locomotion.surfaces; }

void ProceduralHuman::setTouchables(SurfaceDetector* value) { locomotion.surfaces = value; }

bool ProceduralHuman::autoTouch() const { return locomotion.touch.autoTouch; }

void ProceduralHuman::setAutoTouch(bool value) { locomotion.touch.autoTouch = value; }

bool ProceduralHuman::touchSlide() const { return locomotion.touch.slide; }

void ProceduralHuman::setTouchSlide(bool value) { locomotion.touch.slide = value; }

bool ProceduralHuman::touch(const Vec3& point, const TouchOptions& options) {
  return locomotion.touch.touch(point, locomotion.touchMotion(), locomotion.surfaces, options);
}

void ProceduralHuman::releaseTouch(std::optional<Side> side) { locomotion.touch.release(side); }

TouchPhase ProceduralHuman::touchPhase(Side side) const { return locomotion.touch.phase(side); }

bool ProceduralHuman::jump(const std::optional<JumpIntent>& intent) { return locomotion.requestJump(intent); }

void ProceduralHuman::update(double dt) {
  if (!(dt > 0)) return;
  // In simulation time (see `clock_`): the maximum steps apply to that time.
  const double total = std::min(dt, maxFrameTime_) * clock_;
  int steps = static_cast<int>(std::ceil(total / maxTimeStep_ - 1e-9));
  if (steps < 1) steps = 1;
  const double step = total / steps;
  for (int i = 0; i < steps; ++i) {
    const bool navigating = navigation.active;
    if (planOnLanding_ && !locomotion.body.state.airborne) {
      planOnLanding_ = false;
      if (navigation.active) moveTo(routeTarget_, MoveToOptions{routeRun_, true});
    }
    replanIfStuck(step);
    navigation.update(step);
    // How far it will get (for the touch gesture: on a short stretch, it
    // stops before the hand arrives).
    locomotion.travelLimit = navigation.active ? navigation.remaining()
                                              : std::numeric_limits<double>::infinity();
    locomotion.update(step);
    emitEvents(navigating);
  }
}

// ---------- State ----------

const Vec3& ProceduralHuman::position() const { return locomotion.body.state.position; }

double ProceduralHuman::speed() const { return locomotion.speed() * clock_; }

Vec3 ProceduralHuman::velocity() const {
  Vec3 v = locomotion.velocity();
  v.multiplyScalar(clock_);
  return v;
}

double ProceduralHuman::heading() const { return locomotion.body.state.heading; }

bool ProceduralHuman::airborne() const { return locomotion.body.state.airborne; }

JumpPhase ProceduralHuman::jumpPhase() const { return locomotion.jumping.phase; }

double ProceduralHuman::crouch() const { return locomotion.crouch; }

double ProceduralHuman::balance() const { return locomotion.balance; }

double ProceduralHuman::ledge() const { return locomotion.ledgeBlend; }

GaitMode ProceduralHuman::gaitMode() const { return locomotion.gait.mode; }

double ProceduralHuman::runBlend() const { return locomotion.gait.blend; }

double ProceduralHuman::runPace() const { return locomotion.gait.pace; }

const Vec3* ProceduralHuman::moveTarget() const { return navigation.active ? &navigation.target : nullptr; }

std::optional<std::vector<Vec3>> ProceduralHuman::movePath() const {
  if (!navigation.active || navigation.path.empty()) return std::nullopt;
  std::vector<Vec3> out;
  for (size_t k = static_cast<size_t>(navigation.pathIndex); k < navigation.path.size(); ++k)
    out.push_back(navigation.path[k].clone());
  return out;
}

const FootGroundState& ProceduralHuman::footGround(Side side) const {
  return locomotion.planner.placement(side).state;
}

FootPhase ProceduralHuman::footPhase(Side side) const { return locomotion.feet[sideIndex(side)].phase; }

// ---------- Configuration ----------

bool ProceduralHuman::setConfig(const ConfigPatch& changes, std::vector<std::string>* problems) {
  std::vector<std::string> local;
  if (!validateConfig(changes, mutableConfig_, local)) {
    if (problems != nullptr) *problems = local;
    return false;
  }
  for (const char* key : kConstructionOnlyParams) {
    for (const auto& [name, value] : changes) {
      if (name != key) continue;
      // The only construction-only parameter is `kneePoleDistance`.
      const bool differs =
          !std::holds_alternative<double>(value) || std::get<double>(value) != mutableConfig_.kneePoleDistance;
      if (differs)
        warnings.push_back(std::string("ProceduralHuman.setConfig: ") + key +
                           " only takes effect when the character is created.");
    }
  }
  applyPatch(mutableConfig_, changes);
  scaledConfig_ = scaleConfig(mutableConfig_, bodyScale, geometric_);
  locomotion.planner.syncStepWidth();
  navigation.config = pickMoveToConfig(scaledConfig_);
  return true;
}

bool ProceduralHuman::applyPreset(const std::string& preset, const ConfigPatch& overrides,
                                  std::vector<std::string>* problems) {
  ConfigPatch presetPatch;
  if (!preset.empty() && preset != "default") {
    auto it = stylePresets().find(preset);
    if (it == stylePresets().end()) {
      if (problems != nullptr) problems->push_back("unknown preset \"" + preset + "\"");
      return false;
    }
    presetPatch = it->second;
  }
  std::vector<std::string> local;
  if (!validateConfig(overrides, mutableConfig_, local)) {
    if (problems != nullptr) *problems = local;
    return false;
  }
  ProceduralHumanConfig next = defaultConfig();
  applyPatch(next, presetPatch);
  applyPatch(next, overrides);
  mutableConfig_ = next;
  scaledConfig_ = scaleConfig(mutableConfig_, bodyScale, geometric_);
  locomotion.planner.syncStepWidth();
  navigation.config = pickMoveToConfig(scaledConfig_);
  return true;
}

// ---------- Events ----------

std::function<void()> ProceduralHuman::onFootstep(std::function<void(const FootstepEvent&)> listener) {
  const int id = nextListenerId_++;
  footstepListeners_.push_back(ListenerSlot<FootstepEvent>{id, std::move(listener)});
  return [this, id]() {
    for (auto& slot : footstepListeners_)
      if (slot.id == id) slot.fn = nullptr;
  };
}

std::function<void()> ProceduralHuman::onLiftoff(std::function<void(const LiftoffEvent&)> listener) {
  const int id = nextListenerId_++;
  liftoffListeners_.push_back(ListenerSlot<LiftoffEvent>{id, std::move(listener)});
  return [this, id]() {
    for (auto& slot : liftoffListeners_)
      if (slot.id == id) slot.fn = nullptr;
  };
}

std::function<void()> ProceduralHuman::onLand(std::function<void(const LandEvent&)> listener) {
  const int id = nextListenerId_++;
  landListeners_.push_back(ListenerSlot<LandEvent>{id, std::move(listener)});
  return [this, id]() {
    for (auto& slot : landListeners_)
      if (slot.id == id) slot.fn = nullptr;
  };
}

std::function<void()> ProceduralHuman::onArrive(std::function<void(const ArriveEvent&)> listener) {
  const int id = nextListenerId_++;
  arriveListeners_.push_back(ListenerSlot<ArriveEvent>{id, std::move(listener)});
  return [this, id]() {
    for (auto& slot : arriveListeners_)
      if (slot.id == id) slot.fn = nullptr;
  };
}

std::function<void()> ProceduralHuman::onTouch(std::function<void(const TouchEvent&)> listener) {
  const int id = nextListenerId_++;
  touchListeners_.push_back(ListenerSlot<TouchEvent>{id, std::move(listener)});
  return [this, id]() {
    for (auto& slot : touchListeners_)
      if (slot.id == id) slot.fn = nullptr;
  };
}

// ---------- Lifecycle ----------

void ProceduralHuman::reset() {
  navigation.cancel();
  locomotion.setTargetSpeed(0);
  locomotion.reset();
  for (const Side side : kSides) previousPhase_[sideIndex(side)] = locomotion.feet[sideIndex(side)].phase;
  previousJump_ = locomotion.jumping.phase;
}

void ProceduralHuman::shiftOrigin(const Vec3& offset) {
  locomotion.shift(offset);
  navigation.shift(offset);
}

void ProceduralHuman::restPose() {
  navigation.cancel();
  locomotion.restPose();
}

void ProceduralHuman::dispose() {
  restPose();
  footstepListeners_.clear();
  liftoffListeners_.clear();
  landListeners_.clear();
  arriveListeners_.clear();
  touchListeners_.clear();
}

void ProceduralHuman::emitEvents(bool wasNavigating) {
  for (const Side side : kSides) {
    const FootTarget& foot = locomotion.feet[sideIndex(side)];
    if (previousPhase_[sideIndex(side)] == FootPhase::kSwing && foot.phase != FootPhase::kSwing) {
      emitFootstep(FootstepEvent{side, foot.planted.clone(), speed()});
    }
    previousPhase_[sideIndex(side)] = foot.phase;
  }

  const JumpController& jump = locomotion.jumping;
  if (jump.phase != previousJump_) {
    if (jump.phase == JumpPhase::kAirborne) emitLiftoff(LiftoffEvent{speed()});
    if (jump.phase == JumpPhase::kLanding) emitLand(LandEvent{jump.impactSpeed * clock_});
    previousJump_ = jump.phase;
  }

  if (wasNavigating && !navigation.active) emitArrive(ArriveEvent{position().clone()});
  for (const TouchController::Touched& touched : locomotion.touch.touched)
    emitTouch(TouchEvent{touched.side, touched.point.clone()});
}

void ProceduralHuman::emitFootstep(const FootstepEvent& event) {
  for (const auto& slot : footstepListeners_)
    if (slot.fn != nullptr) slot.fn(event);
}

void ProceduralHuman::emitLiftoff(const LiftoffEvent& event) {
  for (const auto& slot : liftoffListeners_)
    if (slot.fn != nullptr) slot.fn(event);
}

void ProceduralHuman::emitLand(const LandEvent& event) {
  for (const auto& slot : landListeners_)
    if (slot.fn != nullptr) slot.fn(event);
}

void ProceduralHuman::emitArrive(const ArriveEvent& event) {
  for (const auto& slot : arriveListeners_)
    if (slot.fn != nullptr) slot.fn(event);
}

void ProceduralHuman::emitTouch(const TouchEvent& event) {
  for (const auto& slot : touchListeners_)
    if (slot.fn != nullptr) slot.fn(event);
}

std::unique_ptr<ProceduralHuman> createProceduralHuman(const ProceduralHumanOptions& options,
                                                       std::vector<std::string>* problems) {
  return ProceduralHuman::create(options, problems);
}

}  // namespace loco
