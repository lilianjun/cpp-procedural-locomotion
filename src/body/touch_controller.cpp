// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/TouchController.ts.
#include "loco/body/touch_controller.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace loco {
namespace {

constexpr double kDeg = kPi / 180.0;
const Vec3 kUp{0, 1, 0};

// Height at which it looks for walls and columns: somewhat below the
// shoulder (x arm; CMU: -0.5 to +0.4).
constexpr double kSearchDrop = 0.3;
// Search directions: from outwards (0 deg) to almost forward.
constexpr std::array<double, 4> kSearchAngles = {0, 25 * kDeg, 50 * kDeg, 75 * kDeg};
// A wall or column has to go on at least this far above, below and to each
// side of the point (x arm: ~4.5 cm) to rest the palm on it: not the side of
// a railing (it is touched from above), which going up stairs rises ahead
// into the rays, nor a thin post.
constexpr double kWallMinHalfSize = 0.08;
// Walking (and sliding), the top of a railing has to go on at least this far
// ahead (x arm: ~27 cm): not the top of a newel post.
constexpr double kRailMinLength = 0.5;
// Railings: outward offset and forward lead of the downward rays (x arm).
constexpr std::array<double, 3> kRailOut = {0.3, 0.45, 0.6};
constexpr std::array<double, 2> kRailAhead = {0, 0.25};
// Preferred shoulder-wrist distance when touching (x arm): elbow bent,
// ~110 deg; with the bobbing of the gait (+-3-4 cm at the shoulder) it
// arrives somewhat more stretched.
constexpr double kPreferredReach = 0.75;
// Preferred lead of the point relative to the shoulder when touching while
// walking (x arm).
constexpr double kPreferredLead = 0.2;
// The closest to the shoulder a surface is accepted (x arm): any closer,
// the elbow would be very bent.
constexpr double kMinReach = 0.45;
// Saturation of the IK shoulder -> wrist distance (x arm): from where and
// up to how much.
constexpr double kSoftReachKnee = 0.92;
constexpr double kSoftReachMax = 0.99;
// While resting, lets go if the arm would have to stretch more than this
// (x arm): the hand would come off.
constexpr double kMaxStretch = 0.93;
// Walking, the search only takes a surface if the hand can stay on it this
// long before the arm would have to stretch too much (s): `touchHoldTime`,
// at most this. (Walking, the hand lets go anyway when it falls behind or
// the arm doesn't reach: a longer time would only rule out every surface.)
constexpr double kHoldCheckMax = 0.25;
// While walking, lets go when the point is this far behind the shoulder
// (x arm).
constexpr double kReleaseBehind = 0.15;
// How often it looks for surfaces (s).
constexpr double kScanInterval = 0.1;
// Time without seeing the last object touched after which it can be touched
// again (s).
constexpr double kForgetTime = 2;
// While walking, it doesn't touch surfaces facing it head-on (normal .
// direction of travel < -FACING).
constexpr double kFacing = 0.6;
// Sliding: frequency of the spring that carries the hand (Hz; critical) and
// lead of its rest point (x arm).
constexpr double kSlideFrequency = 1.5;
constexpr double kSlideLead = 0.1;
// Sliding: lets go if the arm would have to stretch more than this (x arm).
// More than when touching (MAX_STRETCH): the distance changes slowly, and on
// a low railing the hand rests with the arm almost straight.
constexpr double kMaxSlideStretch = 0.97;
// Sliding: time over which the hand goes from still (it has just touched)
// to following the body (s).
constexpr double kSlideStart = 0.15;
// Sliding along a wall: height the hand lowers to (x arm below the shoulder)
// and over how long (s).
constexpr double kSlideDrop = 0.55;
constexpr double kSlideDropTime = 0.6;
// ... after sliding this far (x arm).
constexpr double kSlideDropAfter = 0.1;
// Sliding: where the ray that sticks the hand to the surface starts (x arm,
// outside the surface).
constexpr double kSlideProbe = 0.2;
// Sliding: the most the normal can turn per arm length traveled (rad): any
// more and it is too curved (radius less than ~arm / SLIDE_MAX_BEND, ~0.5 m)
// and it stops sliding.
constexpr double kSlideMaxBend = 1;
// Following curves (touchCurveRadius): how much more the normal may turn
// than on a surface of that radius (with normals per face it turns in
// jumps).
constexpr double kCurveBendMargin = 1.5;
// Following curves: smoothing of the normal the palm turns with (s;
// SLIDE_NORMAL_TIME along walls).
constexpr double kCurveNormalTime = 0.03;
// Following curves, turning faster than this (rad/s) counts as going round
// something (see `ahead`).
constexpr double kCirclingTurnRate = 0.3;
// Sliding: the surface ends if the normal suddenly turns more than this
// (cosine: a corner).
constexpr double kSlideMinNormal = 0.5;
// Sliding: the surface stops being smooth at a step of more than this,
// outwards or inwards (x arm: ~1.7 cm), such as a pilaster or a recess. The
// hand lets go instead of going over it.
constexpr double kSlideMaxStep = 0.03;
// Sliding: how far ahead of the hand it looks for something sticking out of
// the surface (x arm: ~14 cm), just above it (SLIDE_MAX_STEP): it lets go
// before the fingers get there.
constexpr double kSlideLookahead = 0.25;
// ... and it counts if it faces the hand more than this (cosine: 45 deg).
// Not 30 deg: on a railing up some stairs, the hand starts with the normal
// vertical and the railing itself rises ahead at ~31 deg.
constexpr double kSlideFacing = 0.7;
// Walking (and sliding), it only touches a surface where the hand could
// slide at least this far (x arm: ~55 cm) before a step or something
// sticking out, following it every SLIDE_SAMPLE (x arm). The end of a wall
// or a column is fine: there it touches and lets go.
constexpr double kTouchClearAhead = 1;
constexpr double kSlideSample = 0.15;
// Smoothing of the real velocity of the wrist (s).
constexpr double kActualVelocityTime = 0.03;
// Sliding: smoothing of the normal and of the hand's velocity (s).
constexpr double kSlideNormalTime = 0.1;
constexpr double kSlideVelocityTime = 0.05;
// Fraction of the way back over which the hand goes from still on the
// surface to moving with the body.
constexpr double kReleaseFollow = 0.4;
// Curvature of the hand's path (fraction of the distance, away from the
// shoulder). CMU: 0.14-0.17.
constexpr double kPathBulge = 0.12;
// Cost of exceeding the reach: more than any rotation of the hand (rad^2,
// at most 2*pi^2).
constexpr double kReachCost = 100;
// Directions of the fingers on the surface that it tries when the gesture
// starts.
constexpr int kFingerCandidates = 12;
// To measure the reach: the fingers point like the forearm and a little
// upwards (weight of the vertical).
constexpr double kFingerLift = 0.4;
// The elbow, down and back (and a little outwards).
constexpr double kPoleBack = 0.5;
constexpr double kPoleDown = 0.8;
constexpr double kPoleOut = 0.2;
// How much the resting elbow keeps of the direction it was already bending
// towards (versus down and back).
constexpr double kSwingBendKeep = 0.5;

// `previous` <- `next`, with the sign that leaves it closest to `previous`
// (the same rotation).
void continueSign(Quat& previous, const Quat& next) {
  double sign = previous.dot(next) < 0 ? -1 : 1;
  previous.set(next.x * sign, next.y * sign, next.z * sign, next.w * sign);
}

// `q` <- slerp(q, `target` * `sign`, `t`) without choosing the short path:
// with a fixed `sign`, the rotation always goes the same way even if it
// exceeds 180 deg.
void slerpAlong(Quat& q, const Quat& target, double t, double sign) {
  double bx = target.x * sign;
  double by = target.y * sign;
  double bz = target.z * sign;
  double bw = target.w * sign;
  double cos = q.x * bx + q.y * by + q.z * bz + q.w * bw;
  double a = 0;
  double b = 0;
  if (std::abs(cos) > 1 - 1e-6) {
    a = 1 - t;
    b = t;
  } else {
    double angle = std::acos(cos);
    double sin = std::sin(angle);
    a = std::sin((1 - t) * angle) / sin;
    b = std::sin(t * angle) / sin;
  }
  q.set(q.x * a + bx * b, q.y * a + by * b, q.z * a + bz * b, q.w * a + bw * b).normalize();
}

// Shoulder -> wrist distance for IK: unchanged up to a knee point (from the
// swing's extension, `swing`, with w = 0, to `kneeFraction` of the arm with
// w = 1) and then it saturates (99 % at most).
double softReach(double distance, double swing, double w, double arm, double kneeFraction = kSoftReachKnee) {
  double top = std::max(kSoftReachMax * arm, swing);
  double knee = std::min(swing, top) + (kneeFraction * arm - std::min(swing, top)) * w;
  if (distance <= knee) return distance;
  double room = top - knee;
  if (room < 1e-9) return knee;
  return knee + room * std::tanh((distance - knee) / room);
}

// Leaves in `v` its part perpendicular to `axis` (not unit), normalized; if
// it has none, the downward one.
Vec3& perpendicular(Vec3& v, const Vec3& axis) {
  double length2 = axis.lengthSq();
  if (length2 < 1e-12) return v.normalize();
  v.addScaledVector(axis, -v.dot(axis) / length2);
  if (v.lengthSq() < 1e-10) v.set(0, -1, 0).addScaledVector(axis, axis.y / length2);
  return v.normalize();
}

// Minimum jerk (0 -> 1): bell-shaped speed, with no acceleration at the
// start or at the end.
double minimumJerk(double t) { return t * t * t * (10 + t * (-15 + 6 * t)); }

}  // namespace

TouchController::TouchController(HumanRig& rig, const LocomotionConfig& config) : config_(config) {
  if (rig.root != nullptr) rig.root->updateWorldMatrix(true, true);
  auto add = [&](Side side, const std::optional<ArmBones>& bones, double sign) {
    if (bones.has_value()) hands_[sideIndex(side)] = createHand(side, *bones, sign);
  };
  add(Side::kLeft, rig.leftArm, -1);
  add(Side::kRight, rig.rightArm, 1);
}

TouchPhase TouchController::phase(Side side) const {
  const auto& hand = hands_[sideIndex(side)];
  return hand.has_value() ? hand->phase : TouchPhase::kNone;
}

double TouchController::weight(Side side) const {
  const auto& hand = hands_[sideIndex(side)];
  return hand.has_value() ? hand->weight : 0;
}

void TouchController::reset() {
  for (auto& handOpt : hands_) {
    if (!handOpt.has_value()) continue;
    Hand& hand = *handOpt;
    hand.phase = TouchPhase::kNone;
    hand.weight = 0;
    hand.braced = false;
  }
  cooldown_ = 0;
  scanTimer_ = 0;
  recent_.clear();
  forgetOnMove_.clear();
  hasLastPoint_ = false;
  touched.clear();
}

void TouchController::shift(const Vec3& offset) {
  for (auto& handOpt : hands_) {
    if (!handOpt.has_value()) continue;
    Hand& hand = *handOpt;
    hand.point.add(offset);
    hand.wrist.add(offset);
    hand.anchor.add(offset);
  }
  lastPoint_.add(offset);
}

bool TouchController::touch(const Vec3& point, const TouchMotion& motion, SurfaceDetector* detector,
                            const TouchOptions& options) {
  Side side = options.side.has_value() ? *options.side : sideOf(point, motion.forward);
  auto& handOpt = hands_[sideIndex(side)];
  if (!handOpt.has_value() || !motion.allowed) return false;
  Hand& hand = *handOpt;
  Vec3& normal = c_;
  if (options.normal.has_value()) normal.copy(*options.normal).normalize();
  else estimateNormal(hand, point, detector, normal);
  // Will it reach? From where the shoulder will be when the gesture ends.
  predictShoulder(hand, predicted_);
  contactPose(hand, point, normal, predicted_, a_, q_);
  if (a_.distanceTo(predicted_) > config_.touchMaxReach * hand.armLength) return false;
  begin(hand, point, normal, options.hold.has_value() ? *options.hold : false, nullptr,
        options.slide.has_value() ? *options.slide : slide);
  return true;
}

void TouchController::release(std::optional<Side> side) {
  for (auto& handOpt : hands_) {
    if (!handOpt.has_value()) continue;
    Hand& hand = *handOpt;
    if (side.has_value() && hand.side != *side) continue;
    if (hand.phase == TouchPhase::kReach || hand.phase == TouchPhase::kContact) startRelease(hand);
  }
}

void TouchController::brace(Side side, const Vec3& point, const Vec3& normal, const Vec3& fingers, double weight) {
  auto& handOpt = hands_[sideIndex(side)];
  if (!handOpt.has_value()) return;
  Hand& hand = *handOpt;
  if (!(weight > 0)) {
    if (hand.braced) {
      hand.braced = false;
      hand.phase = TouchPhase::kNone;
      hand.weight = 0;
      hand.hasActual = false;
    }
    return;
  }
  if (!hand.braced) {
    hand.braced = true;
    hand.phase = TouchPhase::kContact;
    hand.hold = true;
    hand.slide = false;
    hand.time = 0;
    hand.bulgeSet = false;
    hand.pathSet = false;
  }
  hand.point.copy(point);
  hand.normal.copy(normal).normalize();
  finger_.copy(fingers).addScaledVector(hand.normal, -fingers.dot(hand.normal)).normalize();
  worldPosition(hand.bones.upperArm, shoulder_);
  contactPose(hand, hand.point, hand.normal, shoulder_, hand.wrist, hand.rotation, &finger_);
  hand.weight = std::min(weight, 1.0);
}

void TouchController::update(const TouchMotion& motion, SurfaceDetector* detector) {
  touched.clear();
  forward_.copy(motion.forward);
  velocity_.copy(motion.velocity).setY(motion.climb);
  turnRate_ = motion.turnRate.has_value() ? *motion.turnRate : 0;
  predictBody_ = motion.predict;
  still_ = motion.still;
  if (!motion.still && !forgetOnMove_.empty()) {
    for (const void* object : forgetOnMove_) recent_.erase(object);
    forgetOnMove_.clear();
  }
  if (motion.position.has_value()) center_.copy(*motion.position);
  double dt = motion.dt;
  dt_ = dt;
  cooldown_ = std::max(cooldown_ - dt, 0.0);
  for (auto& handOpt : hands_) {
    if (!handOpt.has_value()) continue;
    Hand& hand = *handOpt;
    if (hand.phase == TouchPhase::kNone || hand.braced) continue;
    hand.time += dt;
    worldPosition(hand.bones.upperArm, shoulder_);
    // Reaching: count where the shoulder will be when it touches.
    if (hand.phase == TouchPhase::kReach) shoulderAtContact(hand, shoulder_);
    double away = hand.wrist.distanceTo(shoulder_) / hand.armLength;
    if (!motion.allowed && hand.phase != TouchPhase::kRelease) startRelease(hand);
    if (hand.phase == TouchPhase::kReach) {
      double k = std::min(hand.time / config_.touchReachTime, 1.0);
      hand.weight = hand.from + (1 - hand.from) * minimumJerk(k);
      // No longer reaches (the body changed course or stopped early):
      // back.
      if (k > 0.5 && away > 1) startRelease(hand);
      else if (k >= 1 && away > kMaxStretch) startRelease(hand);
      else if (k >= 1) {
        hand.phase = TouchPhase::kContact;
        hand.time = 0;
        hand.weight = 1;
        hand.slideNormal.copy(hand.normal);
        // The real normal of the surface, to follow it while sliding: on a
        // railing on a slope it is not the vertical the palm rests with
        // (with that, the first stretch looked very curved, like a column,
        // and it stopped sliding).
        origin_.copy(hand.point).addScaledVector(hand.normal, kSlideProbe * hand.armLength);
        bool found = detector != nullptr &&
                     detector->cast(origin_, b_.copy(hand.normal).negate(), 2 * kSlideProbe * hand.armLength, hit_);
        hand.slideRawNormal.copy(found ? hit_.normal : hand.normal);
        touched.push_back(Touched{hand.side, hand.point});
      }
    } else if (hand.phase == TouchPhase::kContact) {
      // Walking, the hand slides along the surface while it stays
      // alongside; if it ends (a column already passed, the end of the wall
      // or of the railing), it lets go.
      bool sliding = hand.slide && detector != nullptr && !motion.still;
      if (sliding && !slideAlong(hand, motion, *detector, dt)) startRelease(hand);
      else {
        if (!sliding) hand.slideSpeed = 0;
        // (Sliding, the hand goes beside the shoulder: it only falls behind
        // if the surface escapes it, like a column already passed.)
        bool behind =
            a_.subVectors(hand.point, shoulder_).dot(motion.forward) < -kReleaseBehind * hand.armLength;
        bool done = !hand.hold && hand.time >= config_.touchHoldTime && (motion.still || behind);
        // More stretched only while the hand goes beside the shoulder: from
        // a column left behind (the hand can no longer follow it) it lets go
        // earlier, without reaching the straight arm, where the elbow
        // changes fast. (And at the start of contact: the bobbing of the
        // gait stretches the arm a little more than expected, and letting go
        // at once looked like a bounce.)
        bool beside = sliding && (!behind || hand.time < config_.touchHoldTime);
        if (done || away > (beside ? kMaxSlideStretch : kMaxStretch)) startRelease(hand);
      }
    }
    if (hand.phase == TouchPhase::kRelease) {
      double k = std::min(hand.time / config_.touchReleaseTime, 1.0);
      // From the velocity the hand was carrying (still, or sliding) to the
      // body's.
      a_.lerpVectors(hand.releaseVelocity, velocity_, smoothstep(k / kReleaseFollow));
      hand.anchor.addScaledVector(a_, dt);
      hand.weight = hand.from * (1 - minimumJerk(k));
      if (k >= 1) {
        hand.phase = TouchPhase::kNone;
        hand.weight = 0;
        hand.hasActual = false;
        if (!hand.hold) cooldown_ = config_.touchCooldown;
      }
    }
  }
  if (autoTouch && detector != nullptr) {
    scanTimer_ -= dt;
    if (scanTimer_ <= 0) {
      scanTimer_ = kScanInterval;
      scan(motion, *detector);
    }
  }
}

void TouchController::apply() {
  for (auto& handOpt : hands_) {
    if (!handOpt.has_value()) continue;
    Hand& hand = *handOpt;
    if (hand.phase == TouchPhase::kNone || hand.weight <= 0) continue;
    Bone* upperArm = hand.bones.upperArm;
    Bone* forearm = hand.bones.forearm;
    Bone* handBone = hand.bones.hand;
    double w = hand.weight;
    worldPosition(upperArm, shoulder_);
    worldPosition(forearm, elbow_);
    worldPosition(handBone, swingWrist_);
    std::optional<Vec3> hinge = elbowHinge(hand);

    // Wrist: from the swing to the surface (or, when letting go, back), with
    // the path somewhat curved: away from the shoulder, in the direction it
    // had when it started (otherwise, it could change sides).
    Vec3& end = hand.phase == TouchPhase::kRelease ? hand.anchor : hand.wrist;
    Vec3& line = a_;
    line.subVectors(end, swingWrist_);
    double length = line.length();
    if (!hand.bulgeSet && length > 1e-6) {
      hand.bulge.lerpVectors(swingWrist_, end, 0.5).sub(shoulder_);
      hand.bulge.addScaledVector(line, -hand.bulge.dot(line) / (length * length));
      if (hand.bulge.lengthSq() > 1e-10) hand.bulge.normalize();
      else hand.bulge.set(0, 0, 0);
      hand.bulgeSet = true;
    }
    target_.lerpVectors(swingWrist_, end, w).addScaledVector(hand.bulge, kPathBulge * length * std::sin(kPi * w));
    // Elbow: towards where it is already bent (w = 0, the IK changes
    // nothing) -> down and back with the hand resting. Each direction,
    // perpendicular to its arm: a fixed "down" point was almost on the
    // shoulder-hand line with the arm hanging and the elbow plane turned
    // abruptly.
    perpendicular(swingBend_.subVectors(elbow_, shoulder_), c_.subVectors(swingWrist_, shoulder_));
    // Hand: relative to the forearm (as the wrist moves), from the swing's
    // to the resting one.
    //  - Reaching: the one it will have with the arm already on the surface
    //    (a separate IK). In world, or relative to the forearm still
    //    hanging, they could be almost 180 deg apart (palm towards the
    //    thigh -> towards the wall) and the short way jumped sides.
    //  - Resting: the one that leaves the hand still on the surface with
    //    the real forearm.
    //  - Letting go: from still on the surface it gradually goes with the
    //    forearm as it was when letting go (with the shoulder already past,
    //    the resting one would move away until it turned around).
    if (hand.phase == TouchPhase::kReach) {
      softened(hand, hand.wrist, contactWrist_);
      Vec3& contactAxis = c_;
      contactAxis.subVectors(contactWrist_, shoulder_);
      transport(swingBend_, swingWrist_, shoulder_, contactAxis, bendNow_);
      contactBend(hand, contactAxis, bendNow_, pole_);
      contactPole_.copy(shoulder_).addScaledVector(contactAxis, 0.5).addScaledVector(pole_, hand.armLength);
      upperRest_.copy(upperArm->quaternion);
      forearmRest_.copy(forearm->quaternion);
      TwoBoneIKInput input;
      input.rootBone = upperArm;
      input.middleBone = forearm;
      input.endBone = handBone;
      input.target = contactWrist_;
      input.poleTarget = contactPole_;
      input.preserveEndRotation = false;
      input.hingeAxis = hinge;
      ik_.solve(input);
      worldQuaternion(handBone->parent, contactLocal_);
      contactLocal_.invert().multiply(hand.rotation);
      upperArm->quaternion.copy(upperRest_);
      forearm->quaternion.copy(forearmRest_);
    }
    // Without stretching the arm all the way: the shoulder is not yet where
    // it will be when it touches and the target may be far away; with the
    // arm straight, the elbow changes very fast with the distance and gave
    // jerks. The hanging arm is already almost straight: the saturation
    // starts at its extension (with w = 0 nothing changes) and drops with
    // the gesture.
    Vec3& toTarget = c_;
    toTarget.subVectors(target_, shoulder_);
    double distance = toTarget.length();
    double swingReach = a_.subVectors(swingWrist_, shoulder_).length();
    // Resting (or letting go) the hand does not leave the surface until it
    // lets go (MAX_STRETCH).
    double knee = hand.phase == TouchPhase::kReach ? kSoftReachKnee : hand.slide ? kMaxSlideStretch : kMaxStretch;
    if (distance > 1e-9) toTarget.multiplyScalar(softReach(distance, swingReach, w, hand.armLength, knee) / distance);
    target_.copy(shoulder_).add(toTarget);
    // Elbow, between the swing's and the resting one, both perpendicular to
    // the arm of now: with the arm still hanging, the resting one (down and
    // back) is "back", like the swing's, and does not cross sides.
    transport(swingBend_, swingWrist_, shoulder_, toTarget, bendNow_);
    contactBend(hand, toTarget, bendNow_, bendContact_);
    pole_.lerpVectors(bendNow_, bendContact_, w);
    if (pole_.lengthSq() < 1e-8) pole_.copy(bendContact_);
    pole_.normalize().multiplyScalar(hand.armLength).add(shoulder_).addScaledVector(toTarget, 0.5);
    {
      TwoBoneIKInput input;
      input.rootBone = upperArm;
      input.middleBone = forearm;
      input.endBone = handBone;
      input.target = target_;
      input.poleTarget = pole_;
      input.preserveEndRotation = false;
      input.hingeAxis = hinge;
      ik_.solve(input);
    }
    if (hand.phase != TouchPhase::kReach) {
      // The one that leaves the hand still on the surface with this
      // forearm.
      Quat parent;
      worldQuaternion(handBone->parent, q_);
      parent.copy(q_);
      contactLocal_.copy(parent).invert().multiply(hand.rotation);
      if (hand.phase == TouchPhase::kRelease) {
        if (!hand.releaseLocalSet) {
          hand.releaseLocal.copy(contactLocal_);
          hand.releaseLocalSet = true;
        }
        // In world: from still (rotation) to going with the forearm
        // (parent * releaseLocal).
        double follow = smoothstep(hand.time / (kReleaseFollow * config_.touchReleaseTime));
        qFollow_.copy(parent).multiply(hand.releaseLocal);
        qFollow_.slerpQuaternions(hand.rotation, qFollow_, follow);
        contactLocal_.copy(parent).invert().multiply(qFollow_);
      }
    }
    // On the same side for the whole phase: if the swing's and the resting
    // one end up almost opposite, the short way changed sides from one frame
    // to the next and the hand turned around. (With the sign of each
    // quaternion continuous from one frame to the next: q and -q are the
    // same rotation and, taken from matrices, they can change sign.)
    if (!hand.pathSet) {
      hand.swingQ.copy(handBone->quaternion);
      hand.contactQ.copy(contactLocal_);
      hand.pathSign = hand.swingQ.dot(hand.contactQ) < 0 ? -1 : 1;
      hand.pathSet = true;
    }
    continueSign(hand.swingQ, handBone->quaternion);
    continueSign(hand.contactQ, contactLocal_);
    handBone->quaternion.copy(hand.swingQ);
    slerpAlong(handBone->quaternion, hand.contactQ, w, hand.pathSign);
    updateSubtree(upperArm);
    worldPosition(handBone, a_);
    if (hand.hasActual && dt_ > 0) {
      b_.subVectors(a_, hand.actualWrist).divideScalar(dt_);
      hand.actualVelocity.lerp(b_, 1 - std::exp(-dt_ / kActualVelocityTime));
    } else {
      hand.actualVelocity.set(0, 0, 0);
    }
    hand.actualWrist.copy(a_);
    hand.hasActual = true;
  }
}

// ---------- Search ----------

void TouchController::scan(const TouchMotion& motion, SurfaceDetector& detector) {
  // Where it will go when the hand arrives: following curves, turned with
  // the body (the rays, beside the shoulder of then: with the direction of
  // now they passed beside a thin trunk without seeing it).
  scanForward_.copy(motion.forward).applyAxisAngle(kUp, turnAhead(config_.touchReachTime));
  Candidate& best = candidate_;
  best.score = std::numeric_limits<double>::infinity();
  seenNow_.clear();
  auto known = [&]() -> bool {
    const void* object = hit_.object;
    if (object == nullptr || recent_.find(object) == recent_.end()) return false;
    seenNow_.insert(object);
    return true;
  };
  for (auto& handOpt : hands_) {
    if (!handOpt.has_value()) continue;
    Hand& hand = *handOpt;
    double arm = hand.armLength;
    predictShoulder(hand, predicted_);
    outward(hand, scanForward_, out_);
    // Returns true if the surface is too close to the shoulder (MIN_REACH).
    auto consider = [&](const Vec3& normal, double minLength = 0) -> bool {
      if (known() || hand.phase != TouchPhase::kNone) return false;
      // Walking, what stays beside: not the face it has in front (the end
      // of a wall).
      if (!motion.still && normal.dot(scanForward_) < -kFacing) return false;
      if (hit_.object == nullptr && hasLastPoint_ && hit_.point.distanceTo(lastPoint_) < 2 * arm) return false;
      contactPose(hand, hit_.point, normal, predicted_, a_, q_);
      double reach = a_.distanceTo(predicted_) / arm;
      if (reach < kMinReach) return true;
      if (reach > config_.touchMaxReach) return false;
      // And that it can stay resting the minimum time before having to let
      // go from stretching the arm.
      ahead(predicted_, std::min(config_.touchHoldTime, kHoldCheckMax), later_);
      if (a_.distanceTo(later_) / arm > kMaxStretch) return false;
      double lead = b_.subVectors(hit_.point, predicted_).dot(scanForward_) / arm;
      // Following curves, not what will be behind (touching an object again
      // in the same turn: not the one that just passed).
      if (curves() && lead < -kReleaseBehind) return false;
      double score = std::abs(reach - kPreferredReach) + 0.5 * std::abs(lead - kPreferredLead);
      // Walking, not where the hand would have to let go at once (just
      // before a pilaster). With the real normal: the one of a railing on a
      // slope is not the vertical.
      if (score < best.score &&
          (motion.still || !slide || smoothAhead(hit_.point, hit_.normal, scanForward_, arm, detector, minLength))) {
        best.score = score;
        best.point.copy(hit_.point);
        best.normal.copy(normal);
        best.object = hit_.object;
        best.side = hand.side;
      }
      return false;
    };
    // Walls and columns: horizontal rays somewhat below the shoulder, from
    // outwards to almost forward.
    origin_.copy(predicted_).addScaledVector(kUp, -kSearchDrop * arm);
    for (double angle : kSearchAngles) {
      dir_.copy(out_).multiplyScalar(std::cos(angle)).addScaledVector(scanForward_, std::sin(angle));
      if (!detector.cast(origin_, dir_, config_.touchMaxReach * arm, hit_)) continue;
      bool wall = std::abs(hit_.normal.y) < 0.7 && hit_.normal.dot(dir_) < -0.3;
      if (wall && wideEnough(origin_, dir_, config_.touchMaxReach * arm, arm, detector)) {
        // Too close at chest height (walking close to a wall): lower, at
        // the height the hand drops to when sliding. Otherwise, close to
        // the wall it never touched it (only coming from far away).
        if (consider(hit_.normal)) {
          lowOrigin_.copy(origin_).addScaledVector(kUp, -(kSlideDrop - kSearchDrop) * arm);
          if (detector.cast(lowOrigin_, dir_, config_.touchMaxReach * arm, hit_)) {
            bool low = std::abs(hit_.normal.y) < 0.7 && hit_.normal.dot(dir_) < -0.3;
            if (low && wideEnough(lowOrigin_, dir_, config_.touchMaxReach * arm, arm, detector))
              consider(hit_.normal);
          }
        }
      } else {
        known();
      }
    }
    // Railings: downward rays beside, from shoulder height; their top part,
    // flat.
    for (double outside : kRailOut) {
      for (double ahead : kRailAhead) {
        origin_.copy(predicted_).addScaledVector(out_, outside * arm).addScaledVector(scanForward_, ahead * arm);
        if (!detector.cast(origin_, b_.set(0, -1, 0), arm, hit_)) continue;
        if (hit_.normal.y > 0.8 && hit_.distance > 0.2 * arm) consider(c_.set(0, 1, 0), kRailMinLength);
        else known();
      }
    }
  }
  // The touched ones that are no longer close can be touched again. With
  // margin: a ray can miss a narrow railing from the bobbing of the body.
  for (auto it = recent_.begin(); it != recent_.end();) {
    const void* object = it->first;
    double unseen = it->second;
    if (seenNow_.find(object) != seenNow_.end()) {
      it->second = 0;
      ++it;
    } else if (unseen + kScanInterval > kForgetTime) {
      it = recent_.erase(it);
    } else {
      it->second = unseen + kScanInterval;
      ++it;
    }
  }
  if (cooldown_ > 0 || !motion.allowed || best.score == std::numeric_limits<double>::infinity()) return;
  auto& handOpt = hands_[sideIndex(best.side)];
  if (!handOpt.has_value()) return;
  begin(*handOpt, best.point, best.normal, false, best.object, slide);
  if (best.object != nullptr) recent_[best.object] = 0;
  lastPoint_.copy(best.point);
  hasLastPoint_ = true;
}

// ---------- Geometry ----------

void TouchController::begin(Hand& hand, const Vec3& point, const Vec3& normal, bool hold, const void* object,
                            bool slide) {
  hand.point.copy(point);
  hand.normal.copy(normal);
  hand.hold = hold;
  hand.slide = slide;
  hand.slideSpeed = 0;
  hand.slideDistance = 0;
  hand.slideVelocity.set(0, 0, 0);
  hand.curvePointSet = false;
  hand.curveSpeed = 0;
  hand.object = object;
  hand.from = hand.weight;
  hand.time = 0;
  hand.phase = TouchPhase::kReach;
  hand.bulgeSet = false;
  hand.pathSet = false;
  chooseHandPose(hand, shoulderAtContact(hand, predicted_));
}

// Where the fingers point on the surface: the palm has to face it, but the
// fingers can point up, forward, down... It tries several directions with
// the arm already on the surface (IK) and keeps the one that rotates the
// hand least relative to how it is held now: little forearm twist
// (pronation, +-90 deg at most) and little wrist flexion. With the fingers
// always pointing up, touching a wall to the side required rotating the palm
// ~180 deg relative to the forearm (and the hand flipped over).
void TouchController::chooseHandPose(Hand& hand, const Vec3& shoulder) {
  Bone* upperArm = hand.bones.upperArm;
  Bone* forearm = hand.bones.forearm;
  Bone* handBone = hand.bones.hand;
  Vec3& n = hand.normal;
  e1_.copy(kUp).addScaledVector(n, -n.y);
  if (e1_.lengthSq() < 1e-6) e1_.copy(forward_).addScaledVector(n, -forward_.dot(n));
  e1_.normalize();
  e2_.crossVectors(n, e1_).normalize();
  upperRest_.copy(upperArm->quaternion);
  forearmRest_.copy(forearm->quaternion);
  swingLocal_.copy(handBone->quaternion);
  // Axis of the forearm seen from the hand (to separate the twist from the
  // rest).
  qInverse_.copy(swingLocal_).invert();
  axisLocal_.copy(handBone->position).normalize().applyQuaternion(qInverse_);
  Vec3& now = shoulderNow_;
  worldPosition(upperArm, now);
  outward(hand, forward_, out_);
  std::optional<Vec3> hinge = elbowHinge(hand);
  perpendicular(swingBend_.copy(worldPosition(forearm, swingBend_)).sub(now),
                swingWrist_.copy(worldPosition(handBone, swingWrist_)).sub(now));
  swingWrist_.add(now);
  double best = std::numeric_limits<double>::infinity();
  for (int i = 0; i < kFingerCandidates; i++) {
    double angle = (2 * kPi * i) / kFingerCandidates;
    fingerTry_.copy(e1_).multiplyScalar(std::cos(angle)).addScaledVector(e2_, std::sin(angle));
    contactPose(hand, hand.point, n, shoulder, wristTry_, rotationTry_, &fingerTry_);
    // The arm as it will be, from the shoulder of now (same shoulder ->
    // wrist vector).
    target_.copy(wristTry_).sub(shoulder).add(now);
    Vec3& axis = c_;
    axis.subVectors(target_, now);
    transport(swingBend_, swingWrist_, now, axis, bendNow_);
    contactBend(hand, axis, bendNow_, pole_);
    contactPole_.copy(now).addScaledVector(c_, 0.5).addScaledVector(pole_, hand.armLength);
    upperArm->quaternion.copy(upperRest_);
    forearm->quaternion.copy(forearmRest_);
    TwoBoneIKInput input;
    input.rootBone = upperArm;
    input.middleBone = forearm;
    input.endBone = handBone;
    input.target = target_;
    input.poleTarget = contactPole_;
    input.preserveEndRotation = false;
    input.hingeAxis = hinge;
    ik_.solve(input);
    // Turn of the hand relative to the forearm, from the one of now:
    // torsion about its axis + the rest.
    worldQuaternion(handBone->parent, q_);
    q_.invert().multiply(rotationTry_).premultiply(qInverse_);
    Quat& turn = q_;
    if (turn.w < 0) turn.set(-turn.x, -turn.y, -turn.z, -turn.w);
    double along = turn.x * axisLocal_.x + turn.y * axisLocal_.y + turn.z * axisLocal_.z;
    double twist = 2 * std::atan2(along, turn.w);
    double twistLength = std::hypot(along, turn.w);
    // Rest (flexion and deviation of the wrist): turn * torsion^-1, with
    // torsion = (axis*along, w)/|.|.
    double restW = (turn.w * turn.w + along * along) / twistLength;
    double flex = 2 * std::acos(std::min(1.0, std::abs(restW)));
    // And that it reaches: depending on where the fingers point, the wrist
    // ends up closer or further from the shoulder (up to two palms);
    // going past the reach weighs more than any turn of the hand.
    double over = std::max(wristTry_.distanceTo(shoulder) / hand.armLength - config_.touchMaxReach, 0.0);
    double cost = twist * twist + flex * flex + (over > 0 ? kReachCost + over : 0);
    if (cost < best) {
      best = cost;
      hand.wrist.copy(wristTry_);
      hand.rotation.copy(rotationTry_);
    }
  }
  upperArm->quaternion.copy(upperRest_);
  forearm->quaternion.copy(forearmRest_);
  updateSubtree(upperArm);
}

// Slides the resting hand along the surface, in the direction of travel: a
// (critical) spring carries the point towards the side of the shoulder
// (somewhat ahead), only along the surface (the bobbing of the body doesn't
// move it sideways or up and down), and a short ray sticks it back onto it.
// It starts still (it has just touched) and accelerates until it moves with
// the body, beside the shoulder. Returns false if the surface ended or stops
// being smooth: the ray doesn't find it, hits a corner or a step, or
// something sticks out of it just ahead of the hand.
bool TouchController::slideAlong(Hand& hand, const TouchMotion& motion, SurfaceDetector& detector, double dt) {
  double arm = hand.armLength;
  surfaceDetector_ = &detector;
  Vec3& n = hand.slideNormal;
  // Direction of the sliding: the direction of travel on the surface.
  Vec3& along = slideTangent_;
  along.copy(motion.forward).addScaledVector(n, -motion.forward.dot(n));
  if (along.lengthSq() < 1e-4) return true;  // walks towards the surface: nowhere to slide
  along.normalize();
  // Something sticking out just ahead (a pilaster, a frame): it lets go
  // before the fingers get there. The ray goes grazing the surface, above
  // what counts as smooth; only what faces it counts (not the surface
  // itself, if it curves towards it).
  origin_.copy(hand.point).addScaledVector(n, kSlideMaxStep * arm);
  if (detector.cast(origin_, along, kSlideLookahead * arm, hit_) && hit_.normal.dot(along) < -kSlideFacing)
    return rough(hand);
  // Critical spring towards the rest point, which moves with the body: with
  // its velocity in the damper, the hand doesn't fall behind (with a simple
  // spring, ~25 cm, and on a low railing that stretched the arm).
  double w = 2 * kPi * kSlideFrequency;
  double error = 0;
  double bodySpeed = 0;
  if (curves() && surfaceBeside(hand, motion, n, dt)) {
    // Following curves: towards the point of the surface beside the
    // shoulder, with its speed on it (inside the curve, less than the body:
    // with the body's, the hand got ahead).
    error = a_.subVectors(hand.curvePoint, hand.point).dot(along);
    bodySpeed = hand.curveSpeed * smoothstep(hand.time / kSlideStart);
  } else {
    error = a_.copy(shoulder_).addScaledVector(motion.forward, kSlideLead * arm).sub(hand.point).dot(along);
    // (It comes in little by little: at once, when touching, the hand
    // started with a jerk.)
    bodySpeed = (motion.velocity.x * along.x + motion.velocity.z * along.z) * smoothstep(hand.time / kSlideStart);
  }
  // Never backwards: if it touched ahead of the shoulder, it waits for the
  // body to catch up (otherwise, at the end of a wall it went out over the
  // edge).
  hand.slideSpeed = std::max(hand.slideSpeed + (w * w * error + 2 * w * (bodySpeed - hand.slideSpeed)) * dt, 0.0);
  origin_.copy(hand.point).addScaledVector(along, hand.slideSpeed * dt).addScaledVector(n, kSlideProbe * arm);
  // On a wall, the hand lowers little by little to a relaxed height
  // (touches at chest height; resting while walking, with the arm at
  // shoulder height it looked like a wing). Once it has slid somewhat: on a
  // column it stops sliding before (very curved) and the hand doesn't move.
  if (std::abs(n.y) < 0.7 && hand.slideDistance > kSlideDropAfter * arm) {
    double drop = shoulder_.y - kSlideDrop * arm - hand.point.y;
    origin_.y += drop * (1 - std::exp(-dt / kSlideDropTime));
  }
  if (!detector.cast(origin_, b_.copy(n).negate(), 2 * kSlideProbe * arm, hit_)) return false;
  // A corner: the normal turns abruptly with respect to the previous ray's
  // (not smoothed: on a flat-faced column, fast, the smoothed one stayed
  // behind and looked like a corner).
  if (hit_.normal.dot(hand.slideRawNormal) < kSlideMinNormal) return false;
  // A step (the surface jumps outwards or inwards, with respect to the
  // plane of before): no longer smooth.
  if (std::abs(a_.subVectors(hit_.point, hand.point).dot(hand.slideRawNormal)) > kSlideMaxStep * arm)
    return rough(hand);
  // Very curved (a column): it doesn't slide, it touches and lets go when
  // passing. Going round it, the hand couldn't follow the body and the arm
  // stretched sideways until it let go abruptly.
  double moved = hit_.point.distanceTo(hand.point);
  // (Following curves, up to touchCurveRadius, with margin: with normals
  // per face it turns in jumps.)
  double maxBend = curves()
                       ? std::max(kCurveBendMargin * moved / config_.touchCurveRadius, (moved / arm) * kSlideMaxBend)
                       : (moved / arm) * kSlideMaxBend;
  if (moved > 1e-3 * arm && hit_.normal.angleTo(hand.slideRawNormal) > maxBend) {
    hand.slide = false;
    hand.slideSpeed = 0;
    hand.slideVelocity.set(0, 0, 0);
    return true;
  }
  hand.slideRawNormal.copy(hit_.normal);
  // Smoothed normal (on a flat-faced column it changes in jumps) and the
  // hand turned with it. (Following curves, less: on a thin trunk the normal
  // turns fast and the palm stayed behind, twisted.)
  double k = 1 - std::exp(-dt / (curves() ? kCurveNormalTime : kSlideNormalTime));
  b_.copy(n).lerp(hit_.normal, k).normalize();
  hand.rotation.premultiply(q_.setFromUnitVectors(n, b_));
  n.copy(b_);
  hand.normal.copy(n);
  // Real velocity of the point (to let go without a jerk), smoothed: on a
  // flat-faced column it advances in jumps, and the spring's doesn't work
  // (sticking it back onto the surface it barely advances).
  c_.subVectors(hit_.point, hand.point).divideScalar(std::max(dt, 1e-6));
  hand.slideVelocity.lerp(c_, 1 - std::exp(-dt / kSlideVelocityTime));
  hand.slideDistance += hit_.point.distanceTo(hand.point);
  hand.point.copy(hit_.point);
  Vec3& finger = finger_;
  finger.copy(hand.fingerLocal).applyQuaternion(hand.rotation);
  hand.wrist.copy(hand.point).addScaledVector(n, hand.palmThickness).addScaledVector(finger, -hand.palmLength);
  return true;
}

// Following a curved surface: finds the point of the surface beside the
// shoulder (a little ahead, at the height of the hand), casting from there
// towards it (along `-normal`), and how fast it moves along the surface
// (smoothed). False if it doesn't find it (it then follows the body, as
// along a wall).
bool TouchController::surfaceBeside(Hand& hand, const TouchMotion& motion, const Vec3& normal, double dt) {
  double arm = hand.armLength;
  origin_.copy(shoulder_).addScaledVector(motion.forward, kSlideLead * arm);
  origin_.y = hand.point.y;
  if (surfaceDetector_ == nullptr || !surfaceDetector_->cast(origin_, b_.copy(normal).negate(), arm, hit_))
    return false;
  if (hand.curvePointSet && dt > 0) {
    double speed = c_.subVectors(hit_.point, hand.curvePoint).dot(slideTangent_) / dt;
    hand.curveSpeed += (std::max(speed, 0.0) - hand.curveSpeed) * (1 - std::exp(-dt / kSlideVelocityTime));
  }
  hand.curvePoint.copy(hit_.point);
  hand.curvePointSet = true;
  return true;
}

// The surface stops being smooth (a step, something sticking out ahead):
// stops sliding and forgets the object, so that it can touch it again once
// past (a wall with pilasters, between them). Returns false.
bool TouchController::rough(Hand& hand) {
  if (hand.object != nullptr) recent_.erase(hand.object);
  return false;
}

// Whether the wall hit by a search ray (from `origin` along `dir`) goes on
// WALL_MIN_HALF_SIZE above, below and to each side: the same ray, moved that
// far, also finds a wall.
bool TouchController::wideEnough(const Vec3& origin, const Vec3& dir, double maxDistance, double arm,
                                 SurfaceDetector& detector) {
  Vec3 side = probeAlong_.crossVectors(dir, kUp).normalize();
  const Vec3 offsets[2] = {kUp, side};
  for (const Vec3& offset : offsets) {
    for (double sign : {-1.0, 1.0}) {
      probeOrigin_.copy(origin).addScaledVector(offset, sign * kWallMinHalfSize * arm);
      if (!detector.cast(probeOrigin_, dir, maxDistance, probeHit_) || std::abs(probeHit_.normal.y) >= 0.7)
        return false;
    }
  }
  return true;
}

// Whether the hand could slide from `point` (on a surface with `normal`), in
// the direction of travel, at least TOUCH_CLEAR_AHEAD without a step or
// something sticking out: following the surface every SLIDE_SAMPLE, as
// slideAlong does. Where it ends or turns a corner is fine past `minLength`
// (x arm), and where it curves too much (a column), always: the hand would
// let go there anyway.
bool TouchController::smoothAhead(const Vec3& point, const Vec3& normal, const Vec3& forward, double arm,
                                  SurfaceDetector& detector, double minLength) {
  Vec3& along = probeAlong_;
  along.copy(forward).addScaledVector(normal, -forward.dot(normal));
  if (along.lengthSq() < 1e-4) return true;
  along.normalize();
  SurfaceHit& hit = probeHit_;
  probeOrigin_.copy(point).addScaledVector(normal, kSlideMaxStep * arm);
  if (detector.cast(probeOrigin_, along, kTouchClearAhead * arm, hit) && hit.normal.dot(along) < -kSlideFacing)
    return false;
  Vec3& p = probePoint_;
  Vec3& n = probeNormal_;
  p.copy(point);
  n.copy(normal);
  double step = kSlideSample * arm;
  for (double d = step; d <= kTouchClearAhead * arm + 1e-9; d += step) {
    probeOrigin_.copy(p).addScaledVector(along, step).addScaledVector(n, kSlideProbe * arm);
    bool ends = !detector.cast(probeOrigin_, probeDir_.copy(n).negate(), 2 * kSlideProbe * arm, hit);
    if (ends || hit.normal.dot(n) < kSlideMinNormal) return d - step >= minLength * arm - 1e-9;
    // (Before the step: on a column, a bit further on the surface is already
    // a few centimetres further in.)
    if (hit.normal.angleTo(n) > kSlideSample * kSlideMaxBend) return true;
    if (std::abs(probeDir_.subVectors(hit.point, p).dot(n)) > kSlideMaxStep * arm) return false;
    p.copy(hit.point);
    n.copy(hit.normal);
  }
  return true;
}

void TouchController::startRelease(Hand& hand) {
  if (hand.object != nullptr) {
    // Standing, the object is not touched again while still standing (it
    // touched, let go and touched again without stopping), but it is when
    // starting to walk: another pass (otherwise, walking from one point to
    // another beside the same wall, it only touched it the first time: it
    // didn't lose sight of it). Following curves, walking, it can be
    // touched again in the same turn (going round it, it doesn't lose sight
    // of it).
    if (still_) forgetOnMove_.insert(hand.object);
    else if (curves()) recent_.erase(hand.object);
  }
  hand.curvePointSet = false;
  hand.phase = TouchPhase::kRelease;
  hand.releaseLocalSet = false;
  hand.anchor.copy(hand.hasActual ? hand.actualWrist : hand.wrist);
  hand.releaseVelocity.copy(hand.hasActual ? hand.actualVelocity : hand.slideVelocity);
  hand.slideVelocity.set(0, 0, 0);
  hand.slideSpeed = 0;
  hand.bulgeSet = false;
  hand.pathSet = false;
  hand.from = hand.weight;
  hand.time = 0;
}

// Wrist and orientation of the hand resting on `point` (palm towards the
// surface, center of the palm on the point). The fingers, towards `fingers`
// (in the plane of the surface) or, without it, like the direction shoulder
// (at `shoulder`) -> point on the surface, a little upwards (to measure the
// reach).
void TouchController::contactPose(Hand& hand, const Vec3& point, const Vec3& normal, const Vec3& shoulder,
                                  Vec3& outWrist, Quat& outRotation, const Vec3* fingers) {
  Vec3& finger = finger_;
  if (fingers != nullptr) finger.copy(*fingers);
  else {
    finger.subVectors(point, shoulder).normalize();
    finger.addScaledVector(normal, -finger.dot(normal));
    Vec3& lift = lift_;
    lift.copy(kUp).addScaledVector(normal, -normal.y);
    finger.addScaledVector(lift, kFingerLift);
    if (finger.lengthSq() < 1e-6) finger.copy(lift).addScaledVector(normal, -lift.dot(normal));
    if (finger.lengthSq() < 1e-6) {
      finger.set(normal.y, -normal.x, 0);
      finger.addScaledVector(normal, -finger.dot(normal));
    }
    finger.normalize();
  }
  outWrist.copy(point).addScaledVector(normal, hand.palmThickness).addScaledVector(finger, -hand.palmLength);
  // Orientation: (fingers, palm) from the hand's space -> (finger, -normal).
  Vec3& palm = palm_;
  palm.copy(normal).negate();
  Vec3& side = across_;
  side.crossVectors(finger, palm);
  m1_.makeBasis(finger, palm, side);
  Vec3& localSide = localAcross_;
  localSide.crossVectors(hand.fingerLocal, hand.palmLocal);
  m0_.makeBasis(hand.fingerLocal, hand.palmLocal, localSide).transpose();
  outRotation.setFromRotationMatrix(m1_.multiply(m0_));
}

// Normal of the surface at `point`: with a ray from the shoulder towards it
// or, without a detector, vertical towards the shoulder.
void TouchController::estimateNormal(Hand& hand, const Vec3& point, SurfaceDetector* detector, Vec3& out) {
  worldPosition(hand.bones.upperArm, shoulder_);
  Vec3& toward = a_;
  toward.subVectors(point, shoulder_);
  double distance = toward.length();
  if (detector != nullptr && distance > 1e-6) {
    toward.divideScalar(distance);
    if (detector->cast(shoulder_, toward, distance + 0.1 * hand.armLength, hit_) &&
        hit_.point.distanceTo(point) < 0.1 * hand.armLength) {
      out.copy(hit_.normal);
      return;
    }
  }
  out.subVectors(shoulder_, point).setY(0);
  if (out.lengthSq() < 1e-10) out.set(0, 1, 0);
  out.normalize();
}

// Where the shoulder will be when the hand has finished reaching (in
// `reach`), if the body carries on the same.
Vec3& TouchController::shoulderAtContact(Hand& hand, Vec3& out) {
  worldPosition(hand.bones.upperArm, out);
  return ahead(out, std::max(config_.touchReachTime - hand.time, 0.0), out);
}

// Where the shoulder will be when the gesture ends.
Vec3& TouchController::predictShoulder(Hand& hand, Vec3& out) {
  worldPosition(hand.bones.upperArm, out);
  return ahead(out, config_.touchReachTime, out);
}

// Following curved surfaces (touchCurveRadius > 0).

bool TouchController::circling() const { return curves() && std::abs(turnRate_) > kCirclingTurnRate; }

// Where a point carried by the body (`from`, world) will be in `t` s: as far
// as the body will travel (with acceleration and braking, up to where it
// stops: `travel`; without it, at its velocity), in the direction it goes
// or, following curves, turning at its turn rate (the point turns with the
// body round its position). Into `out` (may be `from`). Before, always at
// its velocity: on a short walk the body stopped before the hand got there
// and the hand came back without touching.
Vec3& TouchController::ahead(const Vec3& from, double t, Vec3& out) {
  if (t <= 0) return out.copy(from);
  double y = from.y + velocity_.y * t;
  if (!predictBody_) return out.copy(from).addScaledVector(velocity_, t);
  double yaw = predictBody_(t, aheadMove_);
  if (circling()) {
    // Going round something: the center advances as predicted along an arc
    // at the turn rate of now (in steps), and the point turns with the body
    // around it. (The body's prediction stops turning when it reaches its
    // desired heading, but going round, the destination keeps moving and
    // the turn goes on.)
    double distance = aheadMove_.length();
    double speed = std::hypot(velocity_.x, velocity_.z);
    if (speed > 1e-6) aheadMove_.set(velocity_.x / speed, 0, velocity_.z / speed);
    else aheadMove_.copy(forward_).setY(0).normalize();
    double w = turnRate_;
    const int steps = 8;
    aheadOffset_.subVectors(from, center_).applyAxisAngle(kUp, w * t);
    out.copy(center_);
    for (int k = 0; k < steps; k++) {
      aheadMove_.applyAxisAngle(kUp, (w * t) / steps / 2);
      out.addScaledVector(aheadMove_, distance / steps);
      aheadMove_.applyAxisAngle(kUp, (w * t) / steps / 2);
    }
    return out.add(aheadOffset_).setY(y);
  }
  aheadOffset_.subVectors(from, center_).applyAxisAngle(kUp, yaw);
  return out.copy(center_).add(aheadMove_).add(aheadOffset_).setY(y);
}

// How much the body will have turned in `t` s (rad), as `ahead` predicts
// it.
double TouchController::turnAhead(double t) {
  if (circling()) return turnRate_ * t;
  return predictBody_ ? predictBody_(t, aheadMove_) : 0;
}

// Hand on the side of the point.
Side TouchController::sideOf(const Vec3& point, const Vec3& forward) {
  // NOTE: this reproduces the TS aliasing exactly: `right` IS this->a_, and
  // the final subVectors below overwrites it, so the dot is a self-dot
  // (>= 0) and the right hand is always picked when it exists. See
  // docs/deviations_touch.md.
  a_.crossVectors(forward, kUp);
  bool hasRight = hands_[sideIndex(Side::kRight)].has_value();
  bool hasLeft = hands_[sideIndex(Side::kLeft)].has_value();
  const Hand* hand = hasRight ? &*hands_[sideIndex(Side::kRight)]
                              : (hasLeft ? &*hands_[sideIndex(Side::kLeft)] : nullptr);
  if (hand == nullptr) return Side::kRight;
  worldPosition(hand->bones.upperArm, b_);
  Vec3& center = b_;
  if (hasLeft && hasRight) {
    worldPosition(hands_[sideIndex(Side::kLeft)]->bones.upperArm, c_);
    center = c_.add(b_).multiplyScalar(0.5);
  }
  return a_.subVectors(point, center).dot(a_) >= 0 ? (hasRight ? Side::kRight : Side::kLeft)
                                                   : (hasLeft ? Side::kLeft : Side::kRight);
}

// Axis of the elbow hinge in the upper arm's local space, as the swing bends
// it (it always leaves it a little bent). Without it, IK derived it from
// the point the elbow aims at and, if that wasn't in the plane of the arm,
// the forearm twist changed from one frame to the next. Undefined if it is
// straight.
std::optional<Vec3> TouchController::elbowHinge(Hand& hand) {
  Bone* upperArm = hand.bones.upperArm;
  Bone* forearm = hand.bones.forearm;
  Bone* handBone = hand.bones.hand;
  worldPosition(upperArm, hingeA_);
  Vec3 upper = worldPosition(forearm, hingeB_);
  upper.sub(hingeA_);
  Vec3 toWrist = worldPosition(handBone, hingeC_);
  toWrist.sub(hingeA_);
  Vec3& axis = hingeAxis_;
  axis.crossVectors(toWrist, upper);
  if (axis.lengthSq() < 1e-6 * upper.lengthSq() * toWrist.lengthSq()) return std::nullopt;
  worldQuaternion(upperArm, hingeQ_);
  hingeQ_.invert();
  axis.normalize().applyQuaternion(hingeQ_);
  return axis;
}

// Where the elbow points with the hand resting (unit, perpendicular to
// `axis` = shoulder -> wrist): down and back, keeping part of the direction
// it already bends towards. If the hand ends up low and behind (a railing
// already passed), "down and back" runs almost along the arm and what is
// left pointed forward: the blend with the swing's elbow (backward) went
// through zero and the elbow flipped abruptly.
Vec3& TouchController::contactBend(Hand& hand, const Vec3& axis, const Vec3& swingBend, Vec3& out) {
  outward(hand, forward_, out_);
  out.copy(forward_).multiplyScalar(-kPoleBack).addScaledVector(kUp, -kPoleDown).addScaledVector(out_, kPoleOut);
  double length2 = std::max(axis.lengthSq(), 1e-12);
  out.addScaledVector(axis, -out.dot(axis) / length2);
  out.addScaledVector(swingBend, kSwingBendKeep)
      .addScaledVector(axis, (-kSwingBendKeep * swingBend.dot(axis)) / length2);
  if (out.lengthSq() < 1e-10) {
    out.copy(swingBend);
    return perpendicular(out, axis);
  }
  return out.normalize();
}

// `wrist` with the distance to the shoulder saturated like that of the
// resting arm (w = 1).
Vec3& TouchController::softened(Hand& hand, const Vec3& wrist, Vec3& out) {
  double reach = a_.subVectors(wrist, shoulder_).length();
  if (reach < 1e-9) return out.copy(wrist);
  return out.copy(shoulder_).addScaledVector(a_, softReach(reach, 0, 1, hand.armLength) / reach);
}

// The swing's elbow direction (`bend`, perpendicular to shoulder ->
// `swingWrist`) carried with the arm to `axis` by the shortest rotation:
// without twisting it about its axis.
Vec3& TouchController::transport(const Vec3& bend, const Vec3& swingWrist, const Vec3& shoulder, const Vec3& axis,
                                 Vec3& out) {
  axisFrom_.subVectors(swingWrist, shoulder).normalize();
  axisTo_.copy(axis).normalize();
  out.copy(bend).applyQuaternion(qTransport_.setFromUnitVectors(axisFrom_, axisTo_));
  return perpendicular(out, axis);
}

// Outwards, on the side of the hand (horizontal).
Vec3& TouchController::outward(Hand& hand, const Vec3& forward, Vec3& out) {
  return out.crossVectors(forward, kUp).normalize().multiplyScalar(hand.sign);
}

// Hand at rest: lengths and axes of the palm (like HandFingers: left and
// right symmetric).
TouchController::Hand TouchController::createHand(Side side, const ArmBones& bones, double sign) {
  auto pos = [](Bone* b) {
    Vec3 v;
    return b->getWorldPosition(v);
  };
  Vec3 shoulder = pos(bones.upperArm);
  Vec3 elbow = pos(bones.forearm);
  Vec3 wrist = pos(bones.hand);
  double armLength = shoulder.distanceTo(elbow) + elbow.distanceTo(wrist);
  // Bases of index, middle, ring, pinky (in that order).
  std::vector<Vec3> bases;
  Vec3 middlePos;
  bool hasMiddle = false;
  if (bones.fingers.has_value()) {
    const FingerBones& fingers = *bones.fingers;
    const FingerName order[4] = {FingerName::kIndex, FingerName::kMiddle, FingerName::kRing, FingerName::kPinky};
    for (FingerName name : order) {
      const std::vector<Bone*>& chain = fingers.fingers[static_cast<int>(name)];
      if (!chain.empty()) {
        bases.push_back(pos(chain[0]));
        if (name == FingerName::kMiddle) {
          middlePos = bases.back();
          hasMiddle = true;
        }
      }
    }
  }
  Vec3 along;
  Vec3 palm;
  double knuckles = 0;
  if (bases.size() >= 2) {
    Vec3 middle = hasMiddle ? middlePos : Vec3();
    if (!hasMiddle) {
      for (const Vec3& b : bases) middle.add(b);
      middle.divideScalar(static_cast<double>(bases.size()));
    }
    along.copy(middle).sub(wrist);
    knuckles = along.length();
    along.normalize();
    Vec3 lateral = bases[0].clone().sub(bases.back());
    if (sign > 0) palm.crossVectors(lateral, along);
    else palm.crossVectors(along, lateral);
  } else {
    // Without fingers: the hand follows the forearm and the palm faces down
    // in the rest pose (T or A).
    along.copy(wrist).sub(elbow).normalize();
    knuckles = 0.17 * armLength;
    palm.set(0, -1, 0).addScaledVector(along, along.y);
  }
  palm.addScaledVector(along, -palm.dot(along)).normalize();
  Quat inverse;
  bones.hand->getWorldQuaternion(inverse);
  inverse.invert();
  Hand hand;
  hand.side = side;
  hand.sign = sign;
  hand.bones = bones;
  hand.armLength = armLength;
  hand.palmLength = 0.55 * knuckles;
  hand.palmThickness = 0.025 * armLength;
  hand.fingerLocal.copy(along).applyQuaternion(inverse);
  hand.palmLocal.copy(palm).applyQuaternion(inverse);
  return hand;
}

}  // namespace loco
