// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/presets.ts: ready-to-use walking styles (parameter sets on top
// of the defaults). Lengths are those of the reference character.
#pragma once

#include <map>
#include <string>

#include "loco/config.h"

namespace loco {

// Name -> parameter patch (empty patch = 'default', no style).
inline const std::map<std::string, ConfigPatch>& stylePresets() {
  static const std::map<std::string, ConfigPatch> kPresets = {
      {"tired",
       {{"walkSpeed", 0.8},
        {"runSpeed", 2.2},
        {"acceleration", 0.8},
        {"deceleration", 1.8},
        {"stepFrequency", 1.7},
        {"minStepFrequency", 1.2},
        {"stepLength", 0.55},
        {"stepHeight", 0.023},
        {"heelLiftAngle", 15.0},
        {"heelStrikeAngle", 6.0},
        {"walkLean", 15.0},
        {"pelvisTilt", 5.0},
        {"lateralShift", 0.35},
        {"armSwing", 6.0},
        {"armAbduction", 8.0},
        {"elbowBend", 8.0},
        {"idleArmAbduction", 5.0},
        {"idleElbowBend", 6.0},
        {"elbowSwingBend", 5.0},
        {"headStabilization", 0.5},
        {"turnSpeed", 45.0},
        {"jumpSpeed", 2.4}}},
      {"sneaky",
       {{"walkSpeed", 0.7},
        {"runSpeed", 2.5},
        {"acceleration", 1.2},
        {"deceleration", 3.0},
        {"stepFrequency", 1.5},
        {"minStepFrequency", 1.1},
        {"stepLength", 0.5},
        {"stepHeight", 0.059},
        {"dutyFactor", 0.68},
        {"heelLiftAngle", 30.0},
        {"heelStrikeAngle", 3.0},
        {"walkLean", 18.0},
        {"lateralShift", 0.15},
        {"armSwing", 4.0},
        {"armAbduction", 16.0},
        {"elbowBend", 45.0},
        {"idleArmAbduction", 12.0},
        {"idleElbowBend", 40.0},
        {"elbowSwingBend", 5.0},
        {"headStabilization", 0.95},
        {"crouchDepth", 0.4}}},
      {"athletic",
       {{"walkSpeed", 1.3},
        {"runSpeed", 6.0},
        {"jogSpeed", 3.3},
        {"acceleration", 3.0},
        {"deceleration", 4.0},
        {"stepFrequency", 2.1},
        {"stepLength", 0.85},
        {"stepHeight", 0.054},
        {"runStepFrequency", 3.4},
        {"runStepLength", 1.9},
        {"runStepHeight", 0.32},
        {"runLean", 15.0},
        {"armSwing", 18.0},
        {"jogArmSwing", 30.0},
        {"runArmSwing", 45.0},
        {"jumpSpeed", 4.0},
        {"turnSpeed", 120.0},
        {"turnAcceleration", 360.0},
        {"crouchMaxSpeed", 1.2}}},
      {"heavy",
       {{"walkSpeed", 0.9},
        {"runSpeed", 2.4},
        {"acceleration", 0.9},
        {"deceleration", 1.5},
        {"stepFrequency", 1.6},
        {"minStepFrequency", 1.2},
        {"stepLength", 0.6},
        {"stepWidth", 0.3},
        {"stepHeight", 0.032},
        {"heelStrikeAngle", 8.0},
        {"lateralShift", 0.5},
        {"pelvisObliquity", 7.0},
        {"pelvisRotation", 8.0},
        {"armAbduction", 22.0},
        {"idleArmAbduction", 18.0},
        {"armSwing", 11.0},
        {"jumpSpeed", 2.4},
        {"turnSpeed", 45.0}}},
  };
  return kPresets;
}

}  // namespace loco
