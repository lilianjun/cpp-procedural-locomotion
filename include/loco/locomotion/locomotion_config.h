// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/LocomotionConfig.ts.
//
// NOTE: in TypeScript, LocomotionConfig extends PelvisConfig, TorsoConfig,
// ArmConfig and TouchConfig (declared in the body controllers). Here the
// fields are flattened into one struct: field access (`config.pelvisRotation`)
// is identical, and there is no cross-module header dependency.
#pragma once

#include <optional>

namespace loco {

struct LocomotionConfig {
  double walkSpeed = 1.4;
  double runSpeed = 5.0;
  double jogSpeed = 3.0;
  double runStartSpeed = 1.7;
  double runTransition = 0.6;
  double acceleration = 1.5;
  double deceleration = 2.5;
  double speedEasing = 0.35;

  double stepFrequency = 1.9;
  double minStepFrequency = 1.4;
  double stepLength = 0.8;
  std::optional<double> stepWidth;  // null = 80% of the rig's hip width
  double stepHeight = 0.045;

  double dutyFactor = 0.61;
  double walkLandingLead = 0.8;

  double jogStepFrequency = 2.9;
  double jogStepLength = 1.2;
  double jogDutyFactor = 0.35;
  double jogStepHeight = 0.15;
  double jogLean = 10;
  double jogArmSwing = 25;

  double runStepFrequency = 3.2;
  double runStepLength = 1.7;
  double runDutyFactor = 0.28;
  double runStepHeight = 0.3;
  double runHeelLiftAngle = 45;
  double runHeelStrikeAngle = 2;
  double runCrouch = 0.08;
  double runBounce = 0.03;
  double runLandingLead = 0.6;
  double runLean = 14;
  double walkLean = 0;
  double ankleBack = 0.03;
  double idleArmAbduction = 10;
  double idleElbowBend = 14;
  double idleArmForward = -4;
  double runArmAbduction = 9;
  double runElbowBend = 100;
  double runArmSwing = 40;
  double runElbowSwingBend = 10;
  double runArmInward = 30;

  double crouchDepth = 0.32;
  double crouchHipBack = 0.06;
  double crouchPelvisTilt = 15;
  double crouchLean = 20;
  double crouchElbowBend = 35;
  double crouchArmForward = 15;
  double crouchMaxSpeed = 0.8;
  double crouchRate = 1.8;

  double narrowWidth = 0.3;
  double narrowStepWidth = 0.03;
  double narrowMaxSpeed = 0.6;
  double narrowArmAbduction = 50;
  double narrowElbowBend = 15;
  double narrowArmForward = 5;
  double narrowArmSwing = 3;
  double narrowArmTilt = 10;
  double narrowTouchRelax = 0.85;
  double narrowGaze = 20;
  double narrowRate = 2;

  double ledgeWidth = 0.45;
  double ledgeStepWidth = 0.15;
  double ledgeMaxSpeed = 0.35;
  double ledgeKneeBend = 15;
  double ledgeArmAbduction = 14;
  double ledgeArmForward = -12;
  double ledgeElbowBend = 12;
  double ledgeGaze = 30;
  double ledgeRate = 1.5;

  double gravity = 9.81;
  double jumpSpeed = 3.2;
  double jumpCrouch = 0.12;
  double jumpToeOff = 30;
  double jumpTuck = 0.22;
  double jumpLandingPrep = 0.22;
  double landingAbsorb = 0.05;
  double maxLandingDip = 0.25;
  double landingTime = 0.45;
  double liftFraction = 0.22;
  double plantFraction = 0.08;
  double heelLiftAngle = 55;
  double heelStrikeAngle = 20;
  double variation = 1;
  double standKneeBend = 5;
  double stanceKneeBend = 12;
  double loadingKneeBend = 14;

  double idleStepThreshold = 0.03;
  double idleTurnThreshold = 8;

  double turnSpeed = 60;
  double turnAcceleration = 240;
  double maxLateralAcceleration = 3.2;
  double maxTurnPerStep = 60;
  double turnSlowdown = 0.45;

  double lateralShift = 0.25;
  double lateralShiftResponse = 20;

  double toeClearance = 0.02;
  double maxExtraStepHeight = 0.3;
  double maxStepUp = 0.35;
  double maxStepDown = 0.35;
  double maxSlope = 35;
  double maxGapStep = 0.5;
  double maxGapJump = 1;
  double maxGapJumpRun = 1.5;
  double groundProbeHeight = 1.5;
  double groundProbeDepth = 2.5;
  double footProbeHeight = 0.5;
  double footProbeDepth = 0.6;
  double footProbeTolerance = 0.002;
  double kneePoleDistance = 0.6;

  // PelvisConfig
  double pelvisRotation = 5;
  double pelvisObliquity = 4;
  double pelvisTilt = 3;
  double pelvisTiltSwing = 2;
  double pelvisFrequency = 2.5;
  double pelvisDamping = 0.7;

  // TorsoConfig
  double spineCounterRotation = 0.6;
  double chestCounterRotation = 0.6;
  double chestRollShare = 0.35;
  double leanPerAcceleration = 4;
  double maxLean = 6;
  double headStabilization = 0.8;
  double headTurnLead = 0.6;
  double maxHeadTurn = 45;
  double chestTurnLead = 0.3;
  double maxChestTurn = 20;
  double maxTurnLean = 8;
  double trunkFrequency = 4;
  double trunkDamping = 0.6;
  double trunkInertia = 0.5;
  double shoulderTilt = 0.5;
  double headInertia = 1.6;

  // ArmConfig
  double armAbduction = 6;
  double armForward = 0;
  double elbowBend = 22;
  double armSwing = 15;
  double elbowSwingBend = 12;
  double armSwingFrequency = 3.5;
  double armSwingDamping = 0.7;
  double armInertia = 2;
  double shoulderSwing = 0.25;
  double shoulderDrop = 3;
  double shoulderForward = 0;
  double forearmFrequency = 3;
  double handFrequency = 4;
  double fingerCurl = 1;
  double fingerFrequency = 3.5;

  // TouchConfig
  double touchReachTime = 0.75;
  double touchReleaseTime = 0.65;
  double touchHoldTime = 0.25;
  double touchMaxReach = 0.82;
  double touchCooldown = 0.3;
  double touchCurveRadius = 0;
};

// Default values (calibrated for an adult human of ~1.8 m).
inline const LocomotionConfig& defaultLocomotionConfig() {
  static const LocomotionConfig kDefault;
  return kDefault;
}

}  // namespace loco
