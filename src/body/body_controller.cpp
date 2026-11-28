// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/BodyController.ts.
#include "loco/body/body_controller.h"

#include <algorithm>
#include <cmath>

#include "loco/core/transforms.h"

namespace loco {
namespace {

// In the air: how far below it looks for the ground to land on (m).
constexpr double kAirProbeDistance = 50;
// Remaining turn above which it starts braking to turn (rad).
constexpr double kTurnSlowdownStart = (20 * kPi) / 180;
// Slope (rise / run) the ground under the root may have between two frames
// on top of `maxStepUp` / `maxStepDown` before the change counts as a ledge:
// with a long frame, the root moves far and a steep slope also changes a lot.
constexpr double kLedgeSlope = 1;

double moveTowards(double current, double target, double maxDelta) {
  if (std::abs(target - current) <= maxDelta) return target;
  return current + (target > current ? 1 : -1) * maxDelta;
}

// JS Math.sign: 1, -1 or 0.
double signOf(double v) { return v > 0 ? 1 : (v < 0 ? -1 : 0); }

}  // namespace

double wrapAngle(double a) {
  return a - 2 * kPi * std::floor((a + kPi) / (2 * kPi));
}

BodyController::BodyController(Node* root, const Vec3& forward, GroundDetector& detector,
                               const LocomotionConfig& config)
    : root_(root), detector_(detector), config_(config) {
  root->updateWorldMatrix(true, false);
  root->getWorldQuaternion(baseRotation_);
  Quat inverse = baseRotation_;
  inverse.invert();
  forwardLocal_.copy(forward).applyQuaternion(inverse);

  state.position = Vec3();
  state.velocity = Vec3();
  state.speed = 0;
  state.acceleration = 0;
  state.forward = Vec3();
  state.travel = Vec3();
  state.heading = 0;
  state.angularVelocity = 0;
  state.facingOffset = 0;
  state.turnRate = 0;
  state.grounded = true;
  state.groundHeight = 0;
  state.groundUp = 1;
  state.airborne = false;
  state.verticalVelocity = 0;
  state.landingSpeed = 0;
  state.timeSinceLanding = 0;
  state.supportWeights = {{0.5, 0.5}};
  state.supportCenter = Vec3();
  state.shift = Vec3();
  state.com = Vec3();
  refreshState();
}

void BodyController::reset() {
  state.speed = 0;
  state.acceleration = 0;
  speedRate_ = 0;
  state.heading = 0;
  state.angularVelocity = 0;
  state.facingOffset = 0;
  state.turnRate = 0;
  facingRate_ = 0;
  facingTarget = 0;
  headingOverride = std::numeric_limits<double>::quiet_NaN();
  shiftScale = 1;
  state.airborne = false;
  state.verticalVelocity = 0;
  state.landingSpeed = 0;
  state.timeSinceLanding = 0;
  targetHeading = 0;
  applyHeading();
  shiftAmount_ = 0;
  shiftVelocity_ = 0;
  state.shift.set(0, 0, 0);
  readRoot();
  snapToGround(1, kAirProbeDistance, std::numeric_limits<double>::quiet_NaN(),
               std::numeric_limits<double>::quiet_NaN());  // after a teleport the ground may be far away
  writeRoot();
  refreshState();
}

void BodyController::shift(const Vec3& offset) {
  readRoot();
  pos_.add(offset);
  writeRoot();
  followed_ += offset.y;
  BodyState& s = state;
  s.supportCenter.add(offset);
  s.com.add(offset);
  s.groundHeight += offset.y;
}

void BodyController::jump(double verticalVelocity, double elapsed) {
  if (state.airborne) return;
  state.airborne = true;
  state.angularVelocity = 0;
  facingRate_ = 0;
  state.turnRate = 0;
  // Part of this frame already elapsed in the air: the root already rose
  // something.
  const double g = config_.gravity;
  state.verticalVelocity = verticalVelocity - g * elapsed;
  readRoot();
  pos_.y += verticalVelocity * elapsed - 0.5 * g * elapsed * elapsed;
  writeRoot();
}

void BodyController::leap(double verticalVelocity, double horizontal, double heading, double elapsed) {
  if (state.airborne) return;
  state.heading = heading;
  state.facingOffset = 0;
  headingOverride = std::numeric_limits<double>::quiet_NaN();
  facingTarget = 0;
  state.speed = horizontal;
  speedRate_ = 0;
  applyHeading();
  refreshState();
  jump(verticalVelocity, elapsed);
}

double BodyController::timeToLand(double ground) {
  const BodyState& s = state;
  if (!s.airborne) return 0;
  const double g = config_.gravity;
  const double height = std::max(s.position.y - (std::isnan(ground) ? s.groundHeight : ground), 0.0);
  return (s.verticalVelocity + std::sqrt(s.verticalVelocity * s.verticalVelocity + 2 * g * height)) / g;
}

void BodyController::update(double dt) {
  state.landingSpeed = 0;
  state.timeSinceLanding = 0;
  ledge.set(0, 0, 0);
  if (state.airborne) {
    updateAirborne(dt);
    return;
  }

  // Turn: that of the heading and, separately, that of where it faces
  // relative to it.
  const TurnStep turn = nextTurn(state.heading, state.angularVelocity, dt, state.speed);
  state.heading = turn.heading;
  state.angularVelocity = turn.angularVelocity;
  const FacingStep facing = nextFacing(state.facingOffset, facingRate_, dt);
  state.facingOffset = facing.offset;
  facingRate_ = facing.rate;
  state.turnRate = turn.angularVelocity + facing.rate;
  applyHeading();

  // Linear velocity
  const double previous = state.speed;
  const SpeedStep next = nextSpeed(previous, speedRate_, dt);
  state.speed = next.speed;
  speedRate_ = next.rate;
  if (dt > 0) {
    const double raw = (state.speed - previous) / dt;
    state.acceleration += (raw - state.acceleration) * (1 - std::exp(-8 * dt));
  }
  refreshState();
  readRoot();
  // Moved from outside (a teleport): no reference from which to measure a
  // change of level.
  if (pos_.distanceToSquared(written_) > 1e-10) followed_ = std::numeric_limits<double>::quiet_NaN();
  const double fromX = pos_.x;
  const double fromZ = pos_.z;
  pos_.addScaledVector(state.velocity, dt);
  pos_.x += drift.x;
  pos_.z += drift.z;
  drift.set(0, 0, 0);
  snapToGround(1 - std::exp(-10 * dt), config_.groundProbeDepth, fromX, fromZ);
  writeRoot();
}

void BodyController::updateAirborne(double dt) {
  BodyState& s = state;
  Vec3& p = pos_;
  refreshState();
  readRoot();
  p.addScaledVector(s.velocity, dt);
  s.verticalVelocity -= config_.gravity * dt;
  p.y += s.verticalVelocity * dt;
  s.acceleration = 0;
  speedRate_ = 0;
  // It lands wherever: the height it followed before the jump is no longer a
  // reference.
  followed_ = std::numeric_limits<double>::quiet_NaN();

  tmp_.set(p.x, p.y + config_.groundProbeHeight, p.z);
  const bool found = detector_.castDown(tmp_, kAirProbeDistance, rootHit_);
  // Inside a block taller than groundProbeHeight (jumping against it), its
  // top face is not where it lands: it keeps the ground from before.
  if (!found || rootHit_.distance >= 0) {
    s.grounded = found;
    if (found) s.groundHeight = rootHit_.point.y;
  }
  if (s.grounded && s.verticalVelocity <= 0 && p.y <= s.groundHeight) {
    // Part of this frame already elapsed after contact (what the body sank).
    s.timeSinceLanding = std::min((s.groundHeight - p.y) / std::max(-s.verticalVelocity, 1e-6), dt);
    p.y = s.groundHeight;
    s.landingSpeed = -s.verticalVelocity;
    s.verticalVelocity = 0;
    s.airborne = false;
  }
  writeRoot();
}

void BodyController::updateWeightShift(double dt, const std::array<Vec3, 2>& contacts,
                                       const std::array<double, 2>& weights) {
  BodyState& s = state;
  s.supportWeights[0] = weights[0];
  s.supportWeights[1] = weights[1];
  const double total = weights[0] + weights[1];
  if (total > 1e-6) {
    s.supportCenter.copy(contacts[0])
        .multiplyScalar(weights[0] / total)
        .addScaledVector(contacts[1], weights[1] / total);
  } else {
    // In flight (running) there is no support to shift towards: the center
    // is the body itself.
    s.supportCenter.copy(s.position);
  }

  lateral_.crossVectors(Vec3(0, 1, 0), s.forward).normalize();
  const double target =
      tmp_.subVectors(s.supportCenter, s.position).dot(lateral_) * config_.lateralShift * shiftScale;

  const double w = config_.lateralShiftResponse;
  const double accel = w * w * (target - shiftAmount_) - 2 * w * shiftVelocity_;
  shiftVelocity_ += accel * dt;
  shiftAmount_ += shiftVelocity_ * dt;
  s.shift.copy(lateral_).multiplyScalar(shiftAmount_);
}

bool BodyController::isTurning() const {
  return std::abs(wrapAngle(headingTarget() - state.heading)) > 0.01 ||
         std::abs(state.angularVelocity) > 0.01 || std::abs(facingTarget - state.facingOffset) > 0.01 ||
         std::abs(facingRate_) > 0.01;
}

double BodyController::turnRemaining() const {
  return wrapAngle(headingTarget() - state.heading) + (facingTarget - state.facingOffset);
}

void BodyController::reverseTravel() {
  BodyState& s = state;
  s.heading += kPi;
  s.facingOffset = wrapAngle(s.facingOffset - kPi);
  facingTarget = wrapAngle(facingTarget - kPi);
  if (!std::isnan(headingOverride)) headingOverride = wrapAngle(headingOverride + kPi);
  s.travel.negate();
}

double BodyController::predict(double duration, Vec3& outDisplacement, Vec3& outVelocity) {
  const int substeps = 10;
  const double h = duration / substeps;
  double speed = state.speed;
  double rate = speedRate_;
  double heading = state.heading;
  double angularVelocity = state.angularVelocity;
  double offset = state.facingOffset;
  double facingRate = facingRate_;
  outDisplacement.set(0, 0, 0);
  for (int i = 0; i < substeps; i++) {
    const SpeedStep next = nextSpeed(speed, rate, h, cappedTargetSpeed(heading));
    const TurnStep turn = nextTurn(heading, angularVelocity, h, speed);
    const FacingStep facing = nextFacing(offset, facingRate, h);
    const double midHeading = (heading + turn.heading) / 2;
    dirAt(midHeading - state.heading, tmp_);
    outDisplacement.addScaledVector(tmp_, ((speed + next.speed) / 2) * h);
    speed = next.speed;
    rate = next.rate;
    heading = turn.heading;
    angularVelocity = turn.angularVelocity;
    offset = facing.offset;
    facingRate = facing.rate;
  }
  const double yaw = heading - state.heading;
  dirAt(yaw, outVelocity).multiplyScalar(speed);
  predictedAngularVelocity = angularVelocity + facingRate;
  return yaw + offset - state.facingOffset;
}

Vec3& BodyController::dirAt(double yaw, Vec3& out) {
  return out.copy(state.travel).applyAxisAngle(Vec3(0, 1, 0), yaw);
}

BodyController::FacingStep BodyController::nextFacing(double offset, double rate, double dt) {
  const double error = facingTarget - offset;
  if (error == 0 && rate == 0) return {offset, rate};
  const double maxSpeed = (config_.turnSpeed * turnRateScale * kPi) / 180;
  const double maxAccel = (config_.turnAcceleration * turnRateScale * kPi) / 180;
  const double desired =
      signOf(error) * std::min(maxSpeed, std::min(std::sqrt(2 * maxAccel * std::abs(error)), 6 * std::abs(error)));
  const double w = moveTowards(rate, desired, maxAccel * dt);
  // On arrival, at it (without staying a thousandth turning forever).
  if (std::abs(error) < 1e-4 && std::abs(w) < 1e-3) return {facingTarget, 0};
  return {offset + w * dt, w};
}

BodyController::TurnStep BodyController::nextTurn(double heading, double angularVelocity, double dt, double speed) {
  const double maxSpeed =
      std::min((config_.turnSpeed * turnRateScale * kPi) / 180, config_.maxLateralAcceleration / speed);
  const double maxAccel = (config_.turnAcceleration * turnRateScale * kPi) / 180;
  const double error = wrapAngle(headingTarget() - heading);
  const double desired =
      signOf(error) * std::min(maxSpeed, std::min(std::sqrt(2 * maxAccel * std::abs(error)), 6 * std::abs(error)));
  const double w = moveTowards(angularVelocity, desired, maxAccel * dt);
  return {heading + w * dt, w};
}

void BodyController::applyHeading() {
  root_->updateWorldMatrix(true, false);
  q_.copy(baseRotation_).premultiply(qHeading_.setFromAxisAngle(Vec3(0, 1, 0), state.heading + state.facingOffset));
  if (root_->parent != nullptr) {
    root_->parent->getWorldQuaternion(qParent_);
    qParent_.invert().multiply(q_);
    root_->quaternion.copy(qParent_);
  } else {
    root_->quaternion.copy(q_);
  }
  root_->updateWorldMatrix(false, false);
}

void BodyController::readRoot() {
  root_->updateWorldMatrix(true, false);
  root_->getWorldPosition(pos_);
}

void BodyController::writeRoot() {
  // Updates the ancestors, the root and everything hanging from it (a single
  // pass).
  setWorldPosition(root_, pos_);
  state.position.copy(pos_);
  written_.copy(pos_);
}

BodyController::SpeedStep BodyController::nextSpeed(double speed, double rate, double dt, double target) {
  const double dv = target - speed;
  const double scale = dv > 0 ? accelerationScale : std::max(brakeScale, brakeBoost);
  const double maxRate = (dv > 0 ? config_.acceleration : config_.deceleration) * scale;
  // With more (or less) acceleration, the ramp is also shorter (or longer):
  // same shape.
  const double easing = config_.speedEasing / scale;
  if (!(easing > 0) || !(dt > 0)) {
    const double next = moveTowards(speed, target, maxRate * dt);
    return {next, dt > 0 ? (next - speed) / dt : 0};
  }
  // Desired rate: the maximum, except near the target, where it drops just
  // enough to arrive with rate 0 (|rate| ≤ √(2·j·|dv|)) and, at the end,
  // exponentially (≤ k·|dv|) so the acceleration fades without a jump; the
  // real rate approaches it with limited change (j).
  const double jerk = maxRate / easing;
  const double tail = 6 / easing;
  const double desired =
      signOf(dv) * std::min(maxRate, std::min(std::sqrt(2 * jerk * std::abs(dv)), tail * std::abs(dv)));
  // While the acceleration grows, change limited to j; while fading it (the
  // exponential tail), up to 2·j.
  const bool easingOff = signOf(desired) == signOf(rate) && std::abs(desired) < std::abs(rate);
  const double nextRate = moveTowards(rate, desired, (easingOff ? 2 : 1) * jerk * dt);
  const double next = speed + nextRate * dt;
  // On crossing the target (or staying within a ten-thousandth of the change
  // the ramp gives), stay at it. Relative threshold (not fixed m/s) so that
  // a scaled character moves exactly the same.
  if ((target - next) * dv <= 0 || std::abs(target - next) < 1e-4 * maxRate * easing) return {target, 0};
  return {std::max(next, 0.0), nextRate};
}

double BodyController::cappedTargetSpeed(double heading) const {
  const double capped = std::min(std::max(targetSpeed, 0.0), std::min(config_.runSpeed, speedLimit));
  return capped * turnSpeedFactor(wrapAngle(headingTarget() - heading));
}

double BodyController::turnSpeedFactor(double error) const {
  const double x =
      std::min(std::max((std::abs(error) - kTurnSlowdownStart) / (kPi - kTurnSlowdownStart), 0.0), 1.0);
  return 1 - config_.turnSlowdown * x * x * (3 - 2 * x);
}

double BodyController::stoppingDistance(double speed) {
  if (!(config_.speedEasing > 0)) return (speed * speed) / (2 * config_.deceleration);
  const double h = 1.0 / 120;
  double v = speed;
  double rate = speed == state.speed ? speedRate_ : 0;
  double distance = 0;
  for (int i = 0; i < 2400 && v > 0; i++) {
    const SpeedStep next = nextSpeed(v, rate, h, 0);
    distance += ((v + next.speed) / 2) * h;
    v = next.speed;
    rate = next.rate;
  }
  return distance;
}

void BodyController::refreshState() {
  BodyState& s = state;
  root_->getWorldQuaternion(q_);
  s.forward.copy(forwardLocal_).applyQuaternion(q_).setY(0).normalize();
  s.travel.copy(s.forward);
  if (s.facingOffset != 0) s.travel.applyAxisAngle(Vec3(0, 1, 0), -s.facingOffset);
  s.velocity.copy(s.travel).multiplyScalar(s.speed);
  root_->getWorldPosition(s.position);
}

void BodyController::snapToGround(double blend, double depth, double fromX, double fromZ) {
  Vec3& p = pos_;
  double target = groundTarget(depth);
  double ground = rawGround_;
  const double moved = std::hypot(p.x - fromX, p.z - fromZ);
  // First, against the previous height (without raycast); if it looks like a
  // change of level, it is confirmed with the ground where it came from (the
  // ground may have changed underneath, e.g. a rising platform).
  // A gap it crosses in one step (see `gapLine`): it goes over it, at the
  // height it brought (already over it, the ground where it comes from is
  // also the bottom).
  const double over = moved > 0 && gapLine && isLedge(followed_, target, moved)
                          ? gapLine(fromX, fromZ, p.x, p.z, followed_)
                          : std::numeric_limits<double>::quiet_NaN();
  if (std::isfinite(over)) {
    target = over;
    ground = over;
  } else if (moved > 0 && isLedge(followed_, target, moved)) {
    const double toX = p.x;
    const double toZ = p.z;
    p.x = fromX;
    p.z = fromZ;
    const double back = groundTarget(depth);
    if (isLedge(back, target, moved)) {
      target = back;
      ground = rawGround_;
      ledge.set(toX - fromX, 0, toZ - fromZ).normalize();
      state.speed = 0;
      state.velocity.set(0, 0, 0);
      speedRate_ = 0;
    } else {
      p.x = toX;
      p.z = toZ;
    }
  }
  followed_ = target;
  state.grounded = std::isfinite(target);
  if (state.grounded) {
    state.groundHeight = std::isnan(ground) ? target : ground;
    p.y += (target - p.y) * blend;
  }
}

double BodyController::groundTarget(double depth) {
  const Vec3& p = pos_;
  const double groundProbeHeight = config_.groundProbeHeight;
  tmp_.set(p.x, p.y + groundProbeHeight, p.z);
  const bool hit = detector_.castDown(tmp_, groundProbeHeight + depth, rootHit_);
  rawGround_ = hit ? rootHit_.point.y : std::numeric_limits<double>::quiet_NaN();
  state.groundUp = hit ? rootHit_.normal.y : 1;
  return groundLine ? groundLine(p, rawGround_) : rawGround_;
}

bool BodyController::isLedge(double from, double to, double distance) const {
  if (!std::isfinite(from)) return false;
  if (!std::isfinite(to)) return true;
  const double slack = distance * kLedgeSlope;
  return to - from > config_.maxStepUp + slack || from - to > config_.maxStepDown + slack;
}

}  // namespace loco
