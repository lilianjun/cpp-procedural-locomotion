// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/navigation/MoveToController.ts.
//
// Point and click: takes the character to a point on the ground. A layer of
// intention above the locomotion: every frame it reads the state of the body
// (position, direction, heading) and decides the desired speed and heading,
// the same two commands the manual controls give. It doesn't touch the gait,
// the steps or IK.
#pragma once

#include <limits>
#include <vector>

#include "loco/config.h"
#include "loco/locomotion/locomotion_controller.h"
#include "loco/math.h"

namespace loco {

// Point and click: takes the character to a point on the ground.
//
// It is a layer of intention above the locomotion: every frame it reads the
// state of the body (position, direction, heading) and decides the desired
// speed and heading, the same two commands the manual controls give. It
// doesn't touch the gait, the steps or IK.
//
//  - Heading: towards the destination (angle measured from the current
//    direction, without assuming where the model faces). Close to the
//    destination it stays fixed.
//  - Speed: walking or running, limited by
//      · the heading error: if the destination is far to the side, it turns
//        while walking, along a curve whose radius is limited by the distance
//        (it does not stop to turn)
//      · the turning radius: to reach a point at distance d and angle α
//        turning at ω (rad/s) it needs v ≤ ω·d / (2·sin α); otherwise it
//        would circle around it without arriving;
//  - Turning around: with the destination behind (beyond PIVOT_START) it
//    brakes (without stopping completely) and turns towards it in 2–3 large
//    steps (it raises the turn limits of the body and of each step while
//    turning, more the slower it goes), and sets off walking with the
//    destination ahead.
//  - Braking: when the remaining distance is the braking distance (v²/2a,
//    with the body's deceleration), it requests speed 0 just once. The body
//    brakes at a constant rate and stops at the destination, and its
//    prediction (which assumes a constant desired speed) places the last steps
//    correctly. Gradual braking, changing the desired speed every frame,
//    would make the last foot land too far.
//  - It arrives when it stops after braking or, once close, when the
//    destination is no longer ahead (it has passed the closest point).
//  - Along a route (`setTarget` with `path`, see PathPlanner): it heads for a
//    point a little ahead on it (PATH_LOOKAHEAD), so it turns at its corners
//    along curves, and it only brakes on its last stretch.
class MoveToController {
 public:
  MoveToController(LocomotionController& controller, const MoveToConfig& config = MoveToConfig());

  MoveToConfig config;
  // Current destination (world), or (0, 0, 0) when there is none.
  Vec3 target;
  bool active = false;
  // Run (true) or walk towards the destination.
  bool run = false;
  // Route to the destination (world; the last point is `target`), or empty
  // if it goes in a straight line. `pathIndex`: the point it is going to
  // (the previous ones are behind).
  std::vector<Vec3> path;
  int pathIndex = 0;
  // For each point of `path`, whether the stretch that ends at it goes along
  // a narrow path.
  std::vector<bool> narrow;
  // Once there, it turns to face this direction (world, horizontal; NaN x =
  // no): on a narrow path got on from its side, along it.
  Vec3 arrival{std::numeric_limits<double>::quiet_NaN(), 0, 0};

  // New destination. It already turns the heading towards it, even if it is
  // very close. With `path` (world points; the last one, the destination),
  // it goes there along it. `arrival` (null = none): the direction to face
  // once there.
  void setTarget(const Vec3& point, bool run = false, const std::vector<Vec3>& path = {},
                 const std::vector<bool>& narrow = {}, const Vec3* arrival = nullptr);

  // The character was shifted by `offset` (world) without moving: the
  // destination shifts with it.
  void shift(const Vec3& offset);

  // Drops the destination and stops (the manual controls are in charge
  // again).
  void cancel();

  // What is left to walk to the destination (m): along the route, if there
  // is one; 0 without a destination.
  double remaining() const;

  // Horizontal distance to the destination (m); 0 without a destination.
  double distance() const;

  // Decides the desired speed and heading. Call every frame before
  // LocomotionController.update, with the time of that frame (s; without it,
  // it doesn't align itself with the narrow paths of the route).
  void update(double dt = 0);

 private:
  // Point it heads for: on a route, the one `PATH_LOOKAHEAD` ahead along it
  // (or the destination, on its last stretch); otherwise, the destination.
  // It moves on along the route as it goes.
  Vec3& aimPoint();

  // The stretch of the route along a narrow path it is on or about to get on
  // (within NARROW_APPROACH along the route): its index in `path`, or −1.
  int narrowAhead();

  // `p` is already past point `k` of the route, on the stretch after it (its
  // projection on it is ahead of the point), and close to that stretch
  // (within PATH_LOOKAHEAD / 2).
  bool beyond(int k, const Vec3& p);

  // Cosine of the angle between the heading and the stretch `k` of the route
  // (1 = in line with it).
  double alignment(int k);

  // From the stretch it is on to the destination, the route goes along a
  // narrow path.
  bool narrowToEnd();

  // Near or on a narrow stretch of the route, it steps sideways towards its
  // line (see NARROW_APPROACH).
  void alignToNarrow(double dt);

  // At the destination: done, or first it turns to `arrival`.
  void arrive();

  // Turning on the spot to `arrival`: when it faces it and has stopped
  // turning, it has arrived. Meanwhile it moves onto the destination itself
  // (it stopped within `arriveRadius` of it: on a narrow path, off its
  // middle).
  void face(double dt = 0);

  // Turn limits: higher while pivoting and until the turn rate it carried
  // drops to the normal turn speed (if they were cut abruptly on leaving the
  // pivot, the body would overshoot the heading).
  void updateTurnLimits();

  // Direction of the turn (+1 left, −1 right) towards the side of the foot
  // that takes off next: the planted one that has been in stance longer (if
  // one is in the air, the other one).
  double openStepDirection();

  // Cruising speed towards the destination (walking or jogging: around turns,
  // stairs and narrow paths, not a full run).
  double cruiseSpeed();

  // Heading (rad, BodyController convention) pointing towards `point`.
  double headingTo(const Vec3& point);

  // Arrived, it is turning to `arrival`.
  bool facing_ = false;
  // Braking to stop at the destination (it stays on until stopped).
  bool braking_ = false;
  // Turning around by pivoting towards a destination behind (see
  // PIVOT_START).
  bool pivoting_ = false;
  // Coming out of the turn: it accelerates more gently up to cruising speed
  // (see PIVOT_EXIT_ACCELERATION).
  bool exiting_ = false;
  // Direction of the turn (+1 left, −1 right), chosen when it starts
  // pivoting.
  int pivotDirection_ = 1;

  LocomotionController& controller_;
  Vec3 toTarget_;
  Vec3 cross_;
  // Where the route starts (world) and the point ahead on it it heads for.
  Vec3 pathStart_;
  Vec3 aim_;
};

}  // namespace loco
