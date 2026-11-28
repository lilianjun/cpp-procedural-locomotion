// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/presets/mixamo.ts.
//
// Mapping for rigs with Mixamo naming (`mixamorig:*`).
// It uses the names as GLTFLoader leaves them (without `:`), which are the
// ones `inspectSkeleton` shows.
#pragma once

#include <string>
#include <vector>

#include "loco/rig/human_rig.h"

namespace loco {

inline const HumanRigMapping mixamoMapping = [] {
  const auto fingers = [](const std::string& side) {
    FingerMapping m;
    m[(int)FingerName::kThumb] = {"mixamorig" + side + "HandThumb1", "mixamorig" + side + "HandThumb2",
                                  "mixamorig" + side + "HandThumb3"};
    m[(int)FingerName::kIndex] = {"mixamorig" + side + "HandIndex1", "mixamorig" + side + "HandIndex2",
                                  "mixamorig" + side + "HandIndex3"};
    m[(int)FingerName::kMiddle] = {"mixamorig" + side + "HandMiddle1", "mixamorig" + side + "HandMiddle2",
                                   "mixamorig" + side + "HandMiddle3"};
    m[(int)FingerName::kRing] = {"mixamorig" + side + "HandRing1", "mixamorig" + side + "HandRing2",
                                 "mixamorig" + side + "HandRing3"};
    m[(int)FingerName::kPinky] = {"mixamorig" + side + "HandPinky1", "mixamorig" + side + "HandPinky2",
                                  "mixamorig" + side + "HandPinky3"};
    return m;
  };
  const auto arm = [&](const std::string& side, const std::string& shoulder) {
    ArmMapping a;
    a.shoulder = "mixamorig" + shoulder;
    a.upperArm = "mixamorig" + side + "Arm";
    a.forearm = "mixamorig" + side + "ForeArm";
    a.hand = "mixamorig" + side + "Hand";
    a.fingers = fingers(side);
    return a;
  };

  HumanRigMapping m;
  m.hips = "mixamorigHips";
  m.left = LegMapping{"mixamorigLeftUpLeg", "mixamorigLeftLeg", "mixamorigLeftFoot", "mixamorigLeftToeBase",
                      std::nullopt, std::nullopt};
  m.right = LegMapping{"mixamorigRightUpLeg", "mixamorigRightLeg", "mixamorigRightFoot", "mixamorigRightToeBase",
                       std::nullopt, std::nullopt};
  m.spine = "mixamorigSpine";
  m.chest = "mixamorigSpine2";
  m.neck = "mixamorigNeck";
  m.head = "mixamorigHead";
  m.leftArm = arm("Left", "LeftShoulder");
  m.rightArm = arm("Right", "RightShoulder");
  return m;
}();

}  // namespace loco
