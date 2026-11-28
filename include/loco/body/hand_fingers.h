// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/HandFingers.ts.
#pragma once

#include <vector>

#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

// Fingers of a hand: takes them from the model's rest pose to a relaxed hand.
//
// It doesn't assume local axes: in the rest pose it measures the direction of
// each phalanx and the normal of the palm (with the hand rule: left and right
// are symmetric), and from that it derives, in each bone's local space, the
// axis to bend it towards the palm.
class HandFingers {
 public:
  // `sign`: +1 right hand, -1 left. Call with the model in its rest pose.
  HandFingers(Bone* hand, const FingerBones& bones, double sign);

  // Does it have fingers to move?
  bool active() const { return !fingers_.empty(); }

  // Rest pose of the model.
  void resetPose();

  // Relaxed hand: `curl` 0 = the model's rest pose, 1 = relaxed (more = more
  // closed). Works in each phalanx's local space: it can be applied before
  // moving the arm.
  void pose(double curl);

  // Rotates the base of each finger by `angle` rad about `axis` (world): the
  // fingers lag behind when the hand swings. The hand must have its matrix up
  // to date; the fingers' matrices are left pending (whoever moves the arm
  // updates them at the end).
  void sway(const Vec3& axis, double angle);

 private:
  struct Phalanx {
    Bone* bone = nullptr;
    Quat rest;
    // Flexion axis in the bone's local space (bending towards the palm =
    // positive angle).
    Vec3 flexAxis;
  };

  struct Finger {
    FingerName name = FingerName::kThumb;
    std::vector<Phalanx> phalanges;
    // Rotation of the first phalanx in its local space to bring the finger in
    // (or the thumb closer).
    Quat base;
  };

  // World direction (unit) of phalanx `i`: towards the next one, towards its
  // child or, with no child, like the previous one.
  Vec3 direction(const std::vector<Bone*>& chain, int i, Vec3& out);

  std::vector<Finger> fingers_;
  Bone* hand_ = nullptr;
  Quat q_;
  Quat qWorld_;
  Quat qParent_;
};

}  // namespace loco
