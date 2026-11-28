// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/navigation/MoveToController.ts.
#include "loco/navigation/move_to_controller.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "loco/body/body_controller.h"
#include "loco/locomotion/gait_controller.h"
#include "loco/locomotion/jump_controller.h"

namespace loco {
namespace {

// Maximum radius of the curve to turn around towards a destination behind,
// as a fraction of the distance (v ≤ ω·d·fraction).
constexpr double kTurnRadiusFraction = 0.25;
// It only brakes to stop if the destination is ahead (±30°); otherwise, it
// turns first.
const double kBrakeMinCos = std::cos(kPi / 6);
// With the destination beyond this angle (behind), instead of the curve it
// turns around by pivoting: it brakes and turns in two large steps, like a
// person. In the CMU captures, turns of up to ~120° are made without stopping
// walking; 180° turns, braking, in 2–3 steps of ~100–120°.
const double kPivotStart = (120 * kPi) / 180;
// When pivoting, once the destination is within this angle it sets off
// walking towards it.
const double kPivotRelease = (30 * kPi) / 180;
// When pivoting: turn speed and turn acceleration (× turnSpeed,
// turnAcceleration). CMU: up to 120–165 °/s.
constexpr double kPivotTurnRate = 2.5;
// When pivoting: maximum turn per step (× maxTurnPerStep): 180° in 2–3
// steps. Any more and the planted foot had to pivot too much.
constexpr double kPivotTurnPerStep = 2.5;
// Speed while pivoting (× walkSpeed; 0.45 m/s with the default one): it
// doesn't stop completely, so each step already moves in the new direction
// (when stopped, the steps landed in the same place and stepped on each
// other). CMU: 0.3–0.5 m/s.
constexpr double kPivotSpeed = 0.32;
// When pivoting: braking (× deceleration).
constexpr double kPivotBrake = 1.6;
// When coming out of the turn: acceleration (× acceleration) up to cruising
// speed. CMU: 2–3 steps.
constexpr double kPivotExitAcceleration = 0.45;
// With the destination almost straight behind (beyond this angle) it makes
// no difference which way it turns: it turns towards the side of the foot
// that takes off next, which opens the turn (the outer one would cross in
// front of the supporting leg and the knees would collide).
const double kPivotEitherWay = (150 * kPi) / 180;
// Maximum remaining turn requested from the body when pivoting (below 180°,
// so that it doesn't pick the other direction).
const double kPivotMaxSteer = (170 * kPi) / 180;
// Following a route, it heads for the point this far ahead along it (×
// stepLength): it turns at its corners along a curve instead of going point
// to point. Shorter, it would follow it closer and turn more sharply.
constexpr double kPathLookahead = 0.75;
// Narrow paths on the route (see PathPlanner): from this far before one (×
// stepLength, along the route) and while on it, it heads for a closer point
// (NARROW_LOOKAHEAD × stepLength) and steps sideways towards the line of the
// route (NARROW_ALIGN_RATE, 1/s, at most NARROW_ALIGN_SPEED × stepLength per
// s): it gets on it straight, along the middle, even if turning round left
// it to one side.
constexpr double kNarrowApproach = 1.5;
constexpr double kNarrowLookahead = 0.3;
constexpr double kNarrowAlignRate = 3;
constexpr double kNarrowAlignSpeed = 0.4;
// Before getting on a narrow path, the speed (× narrowMaxSpeed) falls with
// the cosine of the turn it still has to make to be in line with it, down to
// this: turning less wide, it doesn't overshoot its end.
constexpr double kNarrowTurnSpeed = 0.35;
// Turning to its final heading (see `arrival`), it has arrived within this
// much of it (rad).
const double kFaceTolerance = (3 * kPi) / 180;

const Vec3 kUp(0, 1, 0);

double mathSign(double v) { return v > 0 ? 1 : (v < 0 ? -1 : 0); }

}  // namespace

MoveToController::MoveToController(LocomotionController& controller, const MoveToConfig& config)
    : config(config), controller_(controller) {}

void MoveToController::setTarget(const Vec3& point, bool run, const std::vector<Vec3>& path,
                                 const std::vector<bool>& narrow, const Vec3* arrival) {
  target.copy(point);
  this->run = run;
  active = true;
  braking_ = false;
  facing_ = false;
  if (arrival && !std::isnan(arrival->x)) this->arrival.copy(*arrival);
  else this->arrival.x = std::numeric_limits<double>::quiet_NaN();
  // Getting on a narrow path from its side: the last steps, on it (see
  // standTarget).
  if (std::isnan(this->arrival.x)) controller_.standTarget.x = std::numeric_limits<double>::quiet_NaN();
  else controller_.standTarget.copy(path.size() > 0 ? path.back() : point);
  pivoting_ = false;
  exiting_ = false;
  this->path.clear();
  this->narrow.clear();
  pathIndex = 0;
  // A single stretch, as a route if it goes along a narrow path (to get on
  // it in line).
  if (path.size() > 1 || (path.size() == 1 && !narrow.empty() && narrow[0])) {
    for (const Vec3& p : path) this->path.push_back(p.clone());
    for (size_t k = 0; k < path.size(); ++k)
      this->narrow.push_back(k < narrow.size() ? narrow[k] : false);
    target.copy(this->path.back());
    pathStart_.copy(controller_.body.state.position);
  }
  controller_.setTargetHeading(headingTo(aimPoint()));
}

void MoveToController::shift(const Vec3& offset) {
  target.add(offset);
  pathStart_.add(offset);
  for (Vec3& p : path) p.add(offset);
}

Vec3& MoveToController::aimPoint() {
  if (path.empty()) return target;
  const Vec3& p = controller_.body.state.position;
  const double lookahead =
      (narrowAhead() >= 0 ? kNarrowLookahead : kPathLookahead) * controller_.config.stepLength;
  // The stretch it is on: the first whose end it hasn't passed yet.
  Vec3 from = pathIndex == 0 ? pathStart_ : path[pathIndex - 1];
  double t = 0;
  while (pathIndex < static_cast<int>(path.size())) {
    const Vec3& to = path[pathIndex];
    const double dx = to.x - from.x;
    const double dz = to.z - from.z;
    const double length2 = dx * dx + dz * dz;
    t = length2 > 1e-12 ? ((p.x - from.x) * dx + (p.z - from.z) * dz) / length2 : 1;
    // Past the end of the stretch, or already close to it and with the next
    // one ahead: to the next. Also if it is already beyond it on the next
    // stretch (with the short aim of narrow paths, it went a little past the
    // point to one side and circled round it); past half the stretch: if the
    // route comes back on itself, before reaching the point it already looks
    // beyond it.
    const bool near = std::hypot(to.x - p.x, to.z - p.z) < lookahead / 2 ||
                      (t > 0.5 && beyond(pathIndex, p));
    if ((t < 1 && !near) || pathIndex == static_cast<int>(path.size()) - 1) break;
    from = to;
    ++pathIndex;
  }
  // From its projection on the stretch, `lookahead` along the route.
  const Vec3& to = path[pathIndex];
  t = std::min(std::max(t, 0.0), 1.0);
  double x = from.x + (to.x - from.x) * t;
  double z = from.z + (to.z - from.z) * t;
  double left = lookahead;
  for (int k = pathIndex; k < static_cast<int>(path.size()); ++k) {
    const Vec3& q = path[k];
    const double d = std::hypot(q.x - x, q.z - z);
    if (d >= left) {
      return aim_.set(x + ((q.x - x) * left) / d, q.y, z + ((q.z - z) * left) / d);
    }
    left -= d;
    x = q.x;
    z = q.z;
  }
  return target;
}

int MoveToController::narrowAhead() {
  if (std::find(narrow.begin(), narrow.end(), true) == narrow.end()) return -1;
  const Vec3& p = controller_.body.state.position;
  const double approach = kNarrowApproach * controller_.config.stepLength;
  Vec3 from = p;
  double along = 0;
  for (int k = pathIndex; k < static_cast<int>(path.size()) && along <= approach; ++k) {
    if (narrow[k]) return k;
    along += std::hypot(path[k].x - from.x, path[k].z - from.z);
    from = path[k];
  }
  return -1;
}

bool MoveToController::beyond(int k, const Vec3& p) {
  if (k + 1 >= static_cast<int>(path.size())) return false;
  const Vec3& a = path[k];
  const Vec3& b = path[k + 1];
  const double dx = b.x - a.x;
  const double dz = b.z - a.z;
  const double length = std::hypot(dx, dz);
  if (length < 1e-6) return true;
  const double along = ((p.x - a.x) * dx + (p.z - a.z) * dz) / length;
  const double off = std::fabs((p.x - a.x) * dz - (p.z - a.z) * dx) / length;
  return along > 0 && off < (kPathLookahead * controller_.config.stepLength) / 2;
}

double MoveToController::alignment(int k) {
  const Vec3& a = k == 0 ? pathStart_ : path[k - 1];
  const Vec3& b = path[k];
  const double length = std::hypot(b.x - a.x, b.z - a.z);
  if (length < 1e-6) return 1;
  const Vec3& f = controller_.body.state.travel;
  return ((b.x - a.x) * f.x + (b.z - a.z) * f.z) / length;
}

bool MoveToController::narrowToEnd() {
  if (path.empty()) return false;
  for (int k = pathIndex; k < static_cast<int>(path.size()); ++k)
    if (!narrow[k]) return false;
  return true;
}

void MoveToController::alignToNarrow(double dt) {
  const int k = narrowAhead();
  const BodyState& state = controller_.body.state;
  if (k < 0 || state.airborne) return;
  const Vec3& a = k == 0 ? pathStart_ : path[k - 1];
  const Vec3& b = path[k];
  const double dx = b.x - a.x;
  const double dz = b.z - a.z;
  const double length = std::hypot(dx, dz);
  if (length < 1e-6) return;
  // Signed distance to the line of the stretch (towards its left, in plan)
  // and how much it closes in on it.
  const double nx = -dz / length;
  const double nz = dx / length;
  const double off = (state.position.x - a.x) * nx + (state.position.z - a.z) * nz;
  const double most = kNarrowAlignSpeed * controller_.config.stepLength * dt;
  const double move = std::max(-most, std::min(most, -off * (1 - std::exp(-kNarrowAlignRate * dt))));
  controller_.body.drift.x += nx * move;
  controller_.body.drift.z += nz * move;
}

void MoveToController::arrive() {
  if (std::isnan(arrival.x)) {
    active = false;
    return;
  }
  facing_ = true;
  face();
}

void MoveToController::face(double dt) {
  const BodyState& state = controller_.body.state;
  controller_.setTargetSpeed(0);
  const double dx = target.x - state.position.x;
  const double dz = target.z - state.position.z;
  const double off = std::hypot(dx, dz);
  const double move = std::min(off, kNarrowAlignSpeed * controller_.config.stepLength * dt);
  if (off > 1e-6) {
    controller_.body.drift.x += (dx / off) * move;
    controller_.body.drift.z += (dz / off) * move;
  }
  controller_.setTargetHeading(headingTo(toTarget_.copy(state.position).add(arrival)));
  const double error = std::fabs(wrapAngle(controller_.targetHeading() - state.heading));
  if (error < kFaceTolerance && !controller_.body.isTurning()) {
    active = false;
    controller_.standTarget.x = std::numeric_limits<double>::quiet_NaN();
  }
}

void MoveToController::cancel() {
  if (!active) return;
  active = false;
  controller_.setTargetSpeed(0);
  controller_.standTarget.x = std::numeric_limits<double>::quiet_NaN();
  controller_.stopPoint.x = std::numeric_limits<double>::quiet_NaN();
}

double MoveToController::remaining() const {
  if (!active) return 0;
  const Vec3& p = controller_.body.state.position;
  if (path.empty()) return distance();
  Vec3 from = p;
  double total = 0;
  for (int k = pathIndex; k < static_cast<int>(path.size()); ++k) {
    total += std::hypot(path[k].x - from.x, path[k].z - from.z);
    from = path[k];
  }
  return total;
}

double MoveToController::distance() const {
  if (!active) return 0;
  const Vec3& p = controller_.body.state.position;
  return std::hypot(target.x - p.x, target.z - p.z);
}

void MoveToController::update(double dt) {
  updateTurnLimits();
  // Where it is going to stand (see LocomotionController.stopPoint).
  if (active) controller_.stopPoint.copy(target);
  else controller_.stopPoint.x = std::numeric_limits<double>::quiet_NaN();
  if (!active) return;
  if (facing_) {
    face(dt);
    return;
  }
  if (dt > 0) alignToNarrow(dt);
  const MoveToConfig& c = config;
  const LocomotionConfig& loco = controller_.config;
  const double distance = this->distance();

  const BodyState& state = controller_.body.state;
  // Jumping a gap, nothing until it touches the ground: with the destination
  // just past the other side, it arrived in the air, and on landing the
  // momentum of the jump carried it a metre further, already without a
  // destination.
  if (state.airborne) return;
  // Along a route, towards a point ahead on it; until the destination is
  // less than that away: then, as in a straight line (it brakes and
  // arrives). On the last stretch, if it goes along a narrow path (there it
  // looks closer), also: it brakes in time.
  const bool lastNarrow = !path.empty() && pathIndex == static_cast<int>(path.size()) - 1 &&
                          narrow[pathIndex];
  const Vec3& aim = lastNarrow ? target : aimPoint();
  const bool onRoute = &aim != &target;
  // Along a narrow path to the end: it brakes according to what is left of
  // it (it doesn't leave it to brake).
  const bool narrowToEnd = this->narrowToEnd();
  const double left = narrowToEnd ? remaining() : distance;
  // Falling from a jump (already on the ground), it neither arrives nor
  // turns; but it brakes if the destination is within its stopping distance,
  // even if it already passed it: if not, it kept asking for the speed from
  // before the jump and, jumping a crack while standing with the destination
  // just past the other side, it sped up on landing and went into the next
  // one. (Taking off, no: braking, it would fall short.)
  const JumpPhase phase = controller_.jumping.phase;
  if (phase != JumpPhase::kGrounded) {
    if (phase != JumpPhase::kLanding) return;
    if ((!onRoute || narrowToEnd) && left - c.arriveRadius <= controller_.body.stoppingDistance(state.speed))
      braking_ = true;
    if (braking_) controller_.setTargetSpeed(0);
    return;
  }
  if (braking_) {
    controller_.setTargetSpeed(0);
    if (state.speed < 1e-3) {
      // Stopped: if it stayed close, it has arrived; if not (e.g. it braked
      // when the destination changed), it carries on.
      if (distance <= c.arriveRadius + c.stopTolerance) arrive();
      else braking_ = false;
    }
    return;
  }

  const double bearing = headingTo(aim) - state.heading;  // angle of the destination to the current direction
  const double aimDistance =
      onRoute ? std::hypot(aim.x - state.position.x, aim.z - state.position.z) : distance;
  const double stopDistance = controller_.body.stoppingDistance(state.speed);
  if ((!onRoute || narrowToEnd) && left - c.arriveRadius <= stopDistance &&
      std::cos(bearing) > kBrakeMinCos) {
    braking_ = true;
    controller_.setTargetSpeed(0);
    return;
  }

  // Destination behind: it brakes and pivots towards it; with the
  // destination already ahead, it sets off walking.
  if (!pivoting_ && std::fabs(bearing) > kPivotStart && aimDistance > c.headingLockRadius) {
    pivoting_ = true;
    // Launched (faster than walking) the turn starts as a curve: by the
    // shorter side.
    const bool either = std::fabs(bearing) > kPivotEitherWay && state.speed <= loco.walkSpeed;
    const double sign = mathSign(bearing);
    pivotDirection_ = either ? static_cast<int>(openStepDirection()) : static_cast<int>(sign == 0 ? 1 : sign);
  } else if (pivoting_ && std::fabs(bearing) < kPivotRelease) {
    pivoting_ = false;
    exiting_ = true;
  }
  if (pivoting_) {
    // In the chosen direction even if the destination is a little shorter
    // the other way (the body turns by the shortest way towards its desired
    // heading: it is asked for at most PIVOT_MAX_STEER).
    const double remainingTurn = mathSign(bearing) == pivotDirection_ || std::fabs(bearing) < kPi / 2
                                     ? bearing
                                     : bearing + 2 * kPi * pivotDirection_;
    controller_.setTargetHeading(state.heading +
                                 pivotDirection_ * std::min(std::fabs(remainingTurn), kPivotMaxSteer));
    controller_.setTargetSpeed(kPivotSpeed * loco.walkSpeed);
    updateTurnLimits();
    return;
  }

  if (onRoute || distance > c.headingLockRadius) {
    controller_.setTargetHeading(state.heading + bearing);
  } else if (distance * std::cos(bearing) <= c.arriveRadius) {
    // Close and the destination is no longer ahead: it is at the closest
    // point.
    controller_.setTargetSpeed(0);
    arrive();
    return;
  }

  // Heading error to the desired one.
  const double error = std::fabs(wrapAngle(controller_.targetHeading() - state.heading));
  const double cosMax = std::cos((c.maxWalkTurnAngle * kPi) / 180);
  const double turnFactor = clamp01((std::cos(error) - cosMax) / (1 - cosMax));

  // Arriving at a narrow path of the route, already at the speed of going
  // along it (it doesn't brake suddenly on getting on), and slower the more
  // it still has to turn to get in line with it: the turn opens less.
  const int narrowStretch = narrowAhead();
  const double cruise = narrowStretch >= 0
                            ? std::min(cruiseSpeed(), loco.narrowMaxSpeed *
                                                         std::max(kNarrowTurnSpeed, alignment(narrowStretch)))
                            : cruiseSpeed();
  const double omega = (loco.turnSpeed * kPi) / 180;
  // Radius of the curve that reaches the destination: r = d / (2·sin α).
  // Turning at ω, v ≤ ω·r; with the lateral acceleration limited (ω ≤ a/v),
  // also v ≤ √(a·r).
  const double twoSin = 2 * std::max(std::fabs(std::sin(bearing)), 1e-3);
  const double turnRadiusLimit =
      std::min((omega * aimDistance) / twoSin, std::sqrt((loco.maxLateralAcceleration * aimDistance) / twoSin));
  // With the destination well to the side (up to PIVOT_START; beyond it
  // pivots) it doesn't stop to turn: it keeps walking along a curve. The
  // body already brakes according to the turn pending (turnSlowdown); here
  // only the radius of the curve (v/ω) is limited to a fraction of the
  // distance so as not to go round the destination: if it is very close, it
  // almost turns on the spot.
  const double turnaroundLimit = omega * aimDistance * kTurnRadiusFraction;
  controller_.setTargetSpeed(std::min(cruise, turnRadiusLimit) * turnFactor +
                             std::min(cruise, turnaroundLimit) * (1 - turnFactor));
}

void MoveToController::updateTurnLimits() {
  BodyController& body = controller_.body;
  const LocomotionConfig& config = controller_.config;
  const double normal = (config.turnSpeed * kPi) / 180;
  const bool boost = active && (pivoting_ || std::fabs(body.state.angularVelocity) > normal);
  // Whole already almost stopped; at walking speed, nothing: arriving fast,
  // it first brakes and then pivots (turning 150 °/s still launched crossed
  // the legs in a very tight curve).
  const double slow = boost ? 1 - smoothstep(body.state.speed / config.walkSpeed) : 0;
  body.turnRateScale = 1 + (kPivotTurnRate - 1) * slow;
  // On receiving the turn while walking fast, it brakes more decidedly than
  // when stopping: if not, the step already in the air landed almost with
  // the whole stride.
  body.brakeScale = active && pivoting_ ? kPivotBrake : 1;
  // Coming out of the turn it accelerates more gently, up to its cruising
  // speed: suddenly, the foot that pivoted stayed well behind with the leg
  // stretched and the next step came out long.
  if (exiting_ && (!active || pivoting_ || body.state.speed >= 0.95 * cruiseSpeed())) exiting_ = false;
  body.accelerationScale = exiting_ ? kPivotExitAcceleration : 1;
  controller_.gait.turnPerStepScale = 1 + (kPivotTurnPerStep - 1) * slow;
}

double MoveToController::openStepDirection() {
  // The stance sides, longest in stance first (stable order: left before
  // right on ties); 'right' when none is in stance.
  Side best = Side::kRight;
  double bestPhase = -std::numeric_limits<double>::infinity();
  bool found = false;
  for (Side side : {Side::kLeft, Side::kRight}) {
    if (!controller_.gait.isStance(side)) continue;
    const double phase = controller_.gait.footPhase(side);
    if (!found || phase > bestPhase) {
      found = true;
      bestPhase = phase;
      best = side;
    }
  }
  return best == Side::kLeft ? 1 : -1;
}

double MoveToController::cruiseSpeed() {
  const LocomotionConfig& loco = controller_.config;
  return run ? std::min(loco.jogSpeed, loco.runSpeed) : loco.walkSpeed;
}

double MoveToController::headingTo(const Vec3& point) {
  const BodyState& state = controller_.body.state;
  toTarget_.subVectors(point, state.position).setY(0);
  if (toTarget_.lengthSq() < 1e-8) return controller_.targetHeading();
  // With respect to the direction of travel (with its back to the wall of a
  // ledge, the body faces elsewhere).
  const Vec3& f = state.travel;
  const double sin = cross_.crossVectors(f, toTarget_).dot(kUp);
  const double cos = f.dot(toTarget_);
  return state.heading + std::atan2(sin, cos);
}

}  // namespace loco
