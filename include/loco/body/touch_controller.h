// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/TouchController.ts.
//
// The TS `TouchConfig` interface is folded into the flat `LocomotionConfig`
// (see loco/locomotion/locomotion_config.h), as with the other body
// controllers; field access (`config.touchReachTime`, ...) is identical.
// TS `auto` (a keyword in C++) is `autoTouch` here; everything else keeps
// its TS name. TS `object: unknown` (identity of the surface hit) is
// `const void*`, as in `SurfaceHit::object`.
#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <vector>

#include "loco/core/pose.h"
#include "loco/ik/two_bone_ik.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "loco/rig/human_rig.h"
#include "loco/terrain/surface_detector.h"

namespace loco {

// When touching, the hand opens: the fingers almost straight (fingerCurl).
inline constexpr double TOUCH_FINGER_CURL = 0.2;

// What each hand is doing: nothing, moving towards the surface, resting on
// it or coming back.
enum class TouchPhase { kNone, kReach, kContact, kRelease };

// Body data for the gesture.
struct TouchMotion {
  double dt = 0;
  // Horizontal direction of travel (unit, world).
  Vec3 forward;
  // Velocity of the body (world, m/s).
  Vec3 velocity;
  // How fast the ground under the body rises (m/s, - going down): on stairs
  // and slopes, where the shoulder will be when the hand gets there.
  double climb = 0;
  // Can it touch now? Walking or standing, with the feet on the ground (not
  // running or jumping).
  bool allowed = false;
  // Standing still: lets go as soon as the minimum time has passed.
  bool still = false;
  // Position of the body (world), how fast it turns (rad/s, like its
  // heading) and a prediction of its motion: `predict(t, out)` puts in `out`
  // how far it will have moved in `t` s (horizontal; with acceleration,
  // braking up to where it stops, and turning towards its heading) and
  // returns how much it will have turned (rad). Without them, it keeps its
  // velocity.
  std::optional<Vec3> position;
  std::optional<double> turnRate;
  std::function<double(double, Vec3&)> predict;
};

struct TouchOptions {
  // Normal of the surface (world, towards the character). Without it, it is
  // looked up with the detector or assumed vertical.
  std::optional<Vec3> normal;
  // Hand; without it, the one on the side of the point.
  std::optional<Side> side;
  // While walking, slide the hand along the surface while it stays alongside
  // (by default, the controller's `slide`). Without sliding, the hand stays
  // still where it touched and is withdrawn when the point is left behind.
  std::optional<bool> slide;
  // Keep the hand resting until `release` (or until it can't reach).
  // Otherwise it is withdrawn as when passing by.
  std::optional<bool> hold;
};

// Touching surfaces with the hand: a column or a wall when passing by, the
// railing of a bridge.
//
// The gesture, measured on the CMU reaches: the hand goes from its swing to
// the surface in ~0.75 s with a bell-shaped speed profile (minimum jerk)
// along a slightly curved path (the elbow bends halfway and straightens at
// the end), rests with the palm towards the surface and the fingers spread,
// stays still while the body passes and hangs down again in ~0.7 s. The arm
// swing keeps going underneath: the gesture is blended with it (`weight`), so
// it starts and ends without jumps.
//
// With a detector, it touches on its own (`autoTouch`): it looks at where
// the shoulder will be when the gesture ends and searches for a wall or
// column to the side (horizontal rays) or a railing (downward rays) within
// reach of the hand. Each object, once while it stays close. It can also be
// requested with `touch`.
class TouchController {
 public:
  // One contact that started in the last update (for the `touch` event).
  struct Touched {
    Side side = Side::kRight;
    Vec3 point;
  };

  TouchController(HumanRig& rig, const LocomotionConfig& config);

  // Look for surfaces and touch them on its own.
  bool autoTouch = true;
  // While walking, slide the hand along the surface while it stays
  // alongside (otherwise, touch and let go).
  bool slide = true;
  // Contacts that started in the last update (for the `touch` event).
  std::vector<Touched> touched;

  // Phase of the gesture of a hand.
  TouchPhase phase(Side side) const;
  // How much the gesture overrides the swing of each hand (0-1): so that
  // the arm opens the fingers.
  double weight(Side side) const;

  // Forgets the gestures in progress (the hand snaps back to its swing).
  void reset();
  // Shifts the stored points (change of world origin).
  void shift(const Vec3& offset);

  // Touch `point` (world). Returns false if it can't: no arm, or the point
  // is out of the hand's reach (taking into account where the body is going,
  // if it is walking).
  bool touch(const Vec3& point, const TouchMotion& motion, SurfaceDetector* detector,
             const TouchOptions& options = {});
  // Withdraws the hand (or both).
  void release(std::optional<Side> side = std::nullopt);

  // Keeps a hand resting on a surface that the caller follows every frame,
  // e.g. the wall behind the back along a ledge: the palm against it at
  // `point` (world) with `normal` (towards the character) and the fingers
  // pointing along `fingers` (on the surface). `weight` (0-1) is how much it
  // overrides the swing: the caller blends it in and out, there is no
  // gesture of reaching or letting go (with 0 the hand goes back to the
  // swing). Takes over any gesture of that hand. After `update` and before
  // `apply`.
  void brace(Side side, const Vec3& point, const Vec3& normal, const Vec3& fingers, double weight);

  // Advances the gestures and, in `autoTouch` mode, looks for surfaces.
  // Before moving the arms (the fingers open with `weight`).
  void update(const TouchMotion& motion, SurfaceDetector* detector);
  // Brings each active hand towards its surface (IK). After the arms and
  // before the twist.
  void apply();

 private:
  struct Hand {
    Side side = Side::kRight;
    // +1 right, -1 left.
    double sign = 1;
    ArmBones bones;
    // Shoulder -> elbow -> wrist (m).
    double armLength = 0;
    // Wrist -> center of the palm (m) and half the thickness of the hand.
    double palmLength = 0;
    double palmThickness = 0;
    // Direction of the fingers and normal of the palm (towards the palm
    // side), in the hand's local space.
    Vec3 fingerLocal;
    Vec3 palmLocal;
    TouchPhase phase = TouchPhase::kNone;
    // How much the gesture overrides the swing (0-1) and its value when the
    // phase started.
    double weight = 0;
    // Resting on a surface that the caller follows every frame (see
    // `brace`): no reaching or letting go.
    bool braced = false;
    double from = 0;
    // Time in the current phase (s).
    double time = 0;
    bool hold = false;
    // Slides the hand along the surface while walking, its speed along it
    // (m/s) and the smoothed normal.
    bool slide = false;
    double slideSpeed = 0;
    // How far it has slid (m).
    double slideDistance = 0;
    Vec3 slideVelocity;
    Vec3 slideNormal;
    Vec3 slideRawNormal;
    // Following a curved surface (touchCurveRadius): the point of the
    // surface beside the shoulder, the hand goes towards it, and its speed
    // along the surface (m/s).
    Vec3 curvePoint;
    bool curvePointSet = false;
    double curveSpeed = 0;
    // Velocity of the hand when letting go (m/s, world): the one it really
    // had.
    Vec3 releaseVelocity;
    // Where the wrist really is (after IK) and its velocity (m/s, smoothed):
    // when letting go, the way back starts from there. If the point was
    // already out of reach (a column left behind), starting from it stopped
    // the arm abruptly, fully stretched.
    Vec3 actualWrist;
    Vec3 actualVelocity;
    bool hasActual = false;
    const void* object = nullptr;
    // Point touched and normal of the surface (world).
    Vec3 point;
    Vec3 normal;
    // Wrist and orientation of the resting hand (world), decided when the
    // gesture starts.
    Vec3 wrist;
    Quat rotation;
    // When letting go, the hand relative to the forearm stays as it was (it
    // comes off the surface with it).
    Quat releaseLocal;
    bool releaseLocalSet = false;
    // When letting go, where the hand comes back from: it starts still on
    // the surface and then moves with the body. With a fixed point, the body
    // moved away from it while the hand came back and the arm whipped
    // backwards.
    Vec3 anchor;
    // Direction of the hand's rotation (+-1), chosen when each phase starts.
    double pathSign = 1;
    bool pathSet = false;
    // Swinging and resting hand (relative to the forearm) of the last frame,
    // with a continuous sign.
    Quat swingQ;
    Quat contactQ;
    // Direction the path curves towards (unit, world; decided when each
    // phase starts).
    Vec3 bulge;
    bool bulgeSet = false;
  };

  struct Candidate {
    Vec3 point;
    Vec3 normal;
    const void* object = nullptr;
    Side side = Side::kRight;
    double score = std::numeric_limits<double>::infinity();
  };

  static Hand createHand(Side side, const ArmBones& bones, double sign);

  void begin(Hand& hand, const Vec3& point, const Vec3& normal, bool hold, const void* object, bool slide);
  void chooseHandPose(Hand& hand, const Vec3& shoulder);
  bool slideAlong(Hand& hand, const TouchMotion& motion, SurfaceDetector& detector, double dt);
  bool surfaceBeside(Hand& hand, const TouchMotion& motion, const Vec3& normal, double dt);
  bool rough(Hand& hand);
  bool wideEnough(const Vec3& origin, const Vec3& dir, double maxDistance, double arm, SurfaceDetector& detector);
  bool smoothAhead(const Vec3& point, const Vec3& normal, const Vec3& forward, double arm, SurfaceDetector& detector,
                   double minLength = 0);
  void startRelease(Hand& hand);
  void contactPose(Hand& hand, const Vec3& point, const Vec3& normal, const Vec3& shoulder, Vec3& outWrist,
                   Quat& outRotation, const Vec3* fingers = nullptr);
  void estimateNormal(Hand& hand, const Vec3& point, SurfaceDetector* detector, Vec3& out);
  Vec3& shoulderAtContact(Hand& hand, Vec3& out);
  Vec3& predictShoulder(Hand& hand, Vec3& out);
  bool curves() const { return config_.touchCurveRadius > 0; }
  Vec3& ahead(const Vec3& from, double t, Vec3& out);
  double turnAhead(double t);
  bool circling() const;
  Side sideOf(const Vec3& point, const Vec3& forward);
  std::optional<Vec3> elbowHinge(Hand& hand);
  Vec3& contactBend(Hand& hand, const Vec3& axis, const Vec3& swingBend, Vec3& out);
  Vec3& softened(Hand& hand, const Vec3& wrist, Vec3& out);
  Vec3& transport(const Vec3& bend, const Vec3& swingWrist, const Vec3& shoulder, const Vec3& axis, Vec3& out);
  Vec3& outward(Hand& hand, const Vec3& forward, Vec3& out);
  void scan(const TouchMotion& motion, SurfaceDetector& detector);

  const LocomotionConfig& config_;
  std::array<std::optional<Hand>, 2> hands_;
  TwoBoneIK ik_;
  double cooldown_ = 0;
  double scanTimer_ = 0;
  // Objects touched on their own that are still close, with the time they
  // have been out of sight (s): they are not repeated until lost from sight
  // (a long wall, once, even if it touches something else in between),
  // unless it let go because the surface stopped being smooth (`rough`).
  // Without an object, the last point touched.
  std::map<const void*, double> recent_;
  std::set<const void*> seenNow_;
  // Objects it let go of while standing: they can be touched again once it
  // walks (another pass).
  std::set<const void*> forgetOnMove_;
  Vec3 lastPoint_;
  bool hasLastPoint_ = false;

  SurfaceHit hit_ = createSurfaceHit();
  // For smoothAhead (it runs in the middle of the search, which uses `hit_`,
  // `origin_` and `dir_`).
  SurfaceHit probeHit_ = createSurfaceHit();
  Vec3 probeOrigin_;
  Vec3 probeDir_;
  Vec3 probePoint_;
  Vec3 probeNormal_;
  Vec3 probeAlong_;
  Vec3 shoulder_;
  Vec3 predicted_;
  Vec3 later_;
  Vec3 slideTangent_;
  // Time of the last update (s).
  double dt_ = 0;
  Vec3 origin_;
  Vec3 lowOrigin_;
  Vec3 dir_;
  Vec3 out_;
  Candidate candidate_;
  Vec3 a_;
  Vec3 b_;
  Vec3 c_;
  Vec3 target_;
  Vec3 pole_;
  Vec3 elbow_;
  Vec3 swingWrist_;
  Quat q_;
  Vec3 contactPole_;
  Vec3 contactWrist_;
  Quat contactLocal_;
  Quat qFollow_;
  Vec3 e1_;
  Vec3 e2_;
  Vec3 fingerTry_;
  Vec3 wristTry_;
  Quat rotationTry_;
  Quat swingLocal_;
  Quat qInverse_;
  Vec3 axisLocal_;
  Vec3 shoulderNow_;
  Vec3 swingBend_;
  Vec3 bendNow_;
  Vec3 axisFrom_;
  Vec3 axisTo_;
  Quat qTransport_;
  Vec3 bendContact_;
  Vec3 hingeA_;
  Vec3 hingeB_;
  Vec3 hingeC_;
  Vec3 hingeAxis_;
  Quat hingeQ_;
  Quat upperRest_;
  Quat forearmRest_;
  Vec3 forward_{0, 0, 1};
  Vec3 velocity_;
  // Body position and turn rate in this update (for the prediction on a
  // curve).
  Vec3 center_;
  // How fast the body turns and how far it will travel (see TouchMotion),
  // in this update.
  double turnRate_ = 0;
  std::function<double(double, Vec3&)> predictBody_;
  // Standing still in this update.
  bool still_ = false;
  Vec3 scanForward_;
  // The detector of this update (for surfaceBeside).
  SurfaceDetector* surfaceDetector_ = nullptr;
  Vec3 aheadMove_;
  Vec3 aheadOffset_;
  Vec3 finger_;
  Vec3 lift_;
  Vec3 palm_;
  Vec3 across_;
  Vec3 localAcross_;
  Mat4 m0_;
  Mat4 m1_;
};

}  // namespace loco
