// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/TwistController.ts.
#pragma once

#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

// Fraction of the axial rotation given to each twist bone.
inline constexpr double TWIST_SHARE = 0.5;

// Angle (rad, in [-PI, PI]) of the component of `q` that rotates about
// `axis` (unit).
double twistAngle(const Quat& q, const Vec3& axis);

// Distributes the twist along arms and legs, like the `twist` bones of game
// rigs.
//
// Twist bones are children of the segment (they are not part of the chain, so
// IK doesn't see them). Every frame, after the skeleton has been posed:
//  - distal (`forearmTwist`, `shinTwist`): they receive `TWIST_SHARE` of the
//    axial rotation of the hand or foot relative to the segment, so that the
//    wrist or ankle doesn't twist abruptly;
//  - proximal (`upperArmTwist`, `thighTwist`): they undo `TWIST_SHARE` of the
//    axial rotation of the segment itself relative to its parent, so that the
//    shoulder or hip doesn't twist.
class TwistController {
 public:
  explicit TwistController(const HumanRig& rig);

  // Number of active twist bones.
  int count() const { return static_cast<int>(links_.size()); }

  // Applies the twist according to the current pose. Call after everything
  // else has posed the skeleton.
  void update();

  // Returns the twist bones to their rest pose.
  void reset();

 private:
  struct TwistLink {
    // Twist bone: child of the segment, outside the chain.
    Bone* bone = nullptr;
    Quat rest;
    // Axis of the segment in the twist bone's local space.
    Vec3 axis;
    // Bone whose axial rotation (relative to its rest pose) is distributed.
    Bone* source = nullptr;
    Quat sourceRest;
    // Axis of the segment in the local rest space of `source`.
    Vec3 sourceAxis;
    // + receives part of the rotation of the distal bone; - compensates part
    // of the rotation of the segment itself.
    double share = 0;
  };

  // @param segment  Bone the twist bone hangs from (thigh, shin, upper arm,
  //                 forearm).
  // @param child    Next bone in the chain: it defines the axis of the
  //                 segment.
  // @param share    > 0: the rotation comes from `child`; < 0: it comes from
  //                 `segment` itself.
  void add(Bone* bone, Bone* segment, Bone* child, double share);

  std::vector<TwistLink> links_;
  Quat delta_;
  Quat q_;
};

}  // namespace loco
