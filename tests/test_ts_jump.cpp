// Port of tests/jump.test.ts.
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "helpers/human_landmarks.h"
#include "helpers/sim.h"
#include "helpers/terrains.h"
#include "loco/config.h"
#include "loco/locomotion/jump_profile.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const double kG = defaultConfig().gravity;
const double kV = defaultConfig().jumpSpeed;

// A standing jump with `intent`, frame by frame: knees, left arm (and
// where the jump takes it), root.
struct JumpFrame {
  JumpPhase phase = JumpPhase::kGrounded;
  double knee = 0, kneeL = 0, kneeR = 0, footYR = 0;
  double arm = 0, armR = 0, ahead = 0, target = 0, z = 0, leg = 0, trunk = 0, footY = 0, pitch = 0, spread = 0, t = 0;
  std::string feet;
  Quat head;
};

const char* phaseName(FootPhase p) {
  switch (p) {
    case FootPhase::kPlant: return "PLANT";
    case FootPhase::kPlanted: return "PLANTED";
    case FootPhase::kLift: return "LIFT";
    case FootPhase::kSwing: return "SWING";
  }
  return "?";
}

struct GaitSummary {
  double slip = 0;
  double stanceIK = 0;
};

struct StandingJump {
  std::vector<JumpFrame> frames;
  int liftoff = -1;
  int land = -1;
  GaitSummary summary;
  World world;
  ProceduralHuman* human = nullptr;
};

StandingJump standingJump(std::optional<JumpIntent> intent, double speed, World world) {
  ProceduralHuman& human = *world.human;
  LocomotionController& loco = human.locomotion;
  double L = human.legLength;
  Node* chest = human.rig.chest != nullptr ? human.rig.chest
                                            : (human.rig.spine != nullptr ? human.rig.spine : human.rig.hips);
  StandingJump out;
  out.human = &human;
  auto unsubLiftoff = human.onLiftoff([&](const LiftoffEvent&) { out.liftoff = static_cast<int>(out.frames.size()); });
  auto unsubLand = human.onLand([&](const LandEvent&) { out.land = static_cast<int>(out.frames.size()); });
  double at = speed > 0 ? 3 : 0.5;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    Landmarks m = humanLandmarks(human);
    auto kneeAngle = [&](int s) {
      return (m.knee[s] - m.hip[s]).angleTo(m.ankle[s] - m.knee[s]) * 180 / M_PI;
    };
    Vec3 u = m.elbow[0] - m.shoulder[0];
    Vec3 ur = m.elbow[1] - m.shoulder[1];
    Quat qc, qh;
    chest->getWorldQuaternion(qc);
    human.rig.head->getWorldQuaternion(qh);
    qc.invert().multiply(qh);
    JumpFrame f;
    f.phase = human.jumpPhase();
    f.knee = std::max(kneeAngle(0), kneeAngle(1));
    f.kneeL = kneeAngle(0);
    f.kneeR = kneeAngle(1);
    f.footYR = m.ankle[1].y;
    // Forward is -Z: the arm angle forward (degrees).
    f.arm = std::atan2(-u.z, -u.y) * 180 / M_PI;
    f.armR = std::atan2(-ur.z, -ur.y) * 180 / M_PI;
    // The left ankle ahead of the right one (m, towards -Z).
    f.ahead = m.ankle[1].z - m.ankle[0].z;
    f.target = loco.jumping.armReach();
    f.z = human.position().z;
    f.feet = std::string(phaseName(human.footPhase(Side::kLeft))) + "/" + phaseName(human.footPhase(Side::kRight));
    f.leg = (m.pelvis.distanceTo(m.ankle[0]) + m.pelvis.distanceTo(m.ankle[1])) / (2 * L);
    f.trunk = std::atan2(-(m.chest.z - m.pelvis.z), m.chest.y - m.pelvis.y) * 180 / M_PI;
    f.footY = m.ankle[0].y;
    f.head = qc;
    // From the ankle to the toes, upwards (x leg: + toe up) and the elbows
    // away from the body (m).
    f.pitch = (m.toe[0].y - m.ankle[0].y) / L;
    f.spread = std::abs(m.elbow[0].x - m.pelvis.x) + std::abs(m.elbow[1].x - m.pelvis.x);
    f.t = static_cast<double>(out.frames.size()) / 60;
    out.frames.push_back(f);
  };
  Recorder r = simulate(world, at + 2.5,
                         {{0, [speed](ProceduralHuman& h) { h.setTargetSpeed(speed); }},
                          {at, [intent](ProceduralHuman& h) { h.jump(intent); }}},
                         opts);
  out.summary = {r.slip, r.stanceIK};
  out.world = std::move(world);
  (void)unsubLiftoff;
  (void)unsubLand;
  return out;
}

StandingJump standingJump() { return standingJump(std::nullopt, 0, createWorld()); }
StandingJump standingJump(std::optional<JumpIntent> intent, double speed) {
  return standingJump(intent, speed, createWorld());
}

// The longest stretch of consecutive frames in which the signal barely
// changes (|delta| < eps).
int longestStill(const std::vector<double>& values, double eps) {
  int run = 0, longest = 0;
  for (size_t i = 1; i < values.size(); ++i) {
    run = std::abs(values[i] - values[i - 1]) < eps ? run + 1 : 0;
    longest = std::max(longest, run);
  }
  return longest;
}

std::vector<JumpFrame> landingFrames(const std::vector<JumpFrame>& frames, int land) {
  std::vector<JumpFrame> out;
  for (size_t i = static_cast<size_t>(land); i < frames.size(); ++i) {
    if (frames[i].phase == JumpPhase::kLanding) out.push_back(frames[i]);
  }
  return out;
}

// Cross-correlation lag of the arm vs its target (frames); >= 2 means the
// arm follows its pendulum instead of being written onto the pose.
int armLag(const std::vector<JumpFrame>& frames, int maxK) {
  std::vector<double> da, dt;
  for (size_t i = 1; i < frames.size(); ++i) {
    da.push_back(frames[i].arm - frames[i - 1].arm);
    dt.push_back(frames[i].target - frames[i - 1].target);
  }
  double best = -std::numeric_limits<double>::infinity();
  int lag = 0;
  for (int k = 0; k <= maxK; ++k) {
    double c = 0;
    for (size_t i = 0; i + static_cast<size_t>(k) < da.size(); ++i) c += dt[i] * da[i + k];
    if (c > best) {
      best = c;
      lag = k;
    }
  }
  return lag;
}

// A platform of STEP m high from z = 0 to z = 6, with the character STEP_EDGE
// m from its edge, facing it (-Z).
const double kStep = 0.8;
const double kStepEdge = 0.15;
World stepWorld() {
  WorldOptions options;
  options.buildTerrain = [](Terrain& g) { g.addBox(Vec3(0, kStep / 2, 3), Vec3(4, kStep, 6)); };
  World world = createWorld(options);
  world.model->position.set(0, kStep, kStepEdge);
  world.model->updateWorldMatrix(true, true);
  world.human->reset();
  return world;
}

JumpIntent intentHeight(double h) {
  JumpIntent intent;
  intent.height = h;
  return intent;
}
JumpIntent intentDistance(double d) {
  JumpIntent intent;
  intent.distance = d;
  return intent;
}
}  // namespace

LOCO_TEST(ts_jump_standing_ballistics) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  std::vector<std::string> events;
  double impact = 0;
  auto unsubLiftoff = human.onLiftoff([&](const LiftoffEvent&) { events.push_back("liftoff"); });
  auto unsubLand = human.onLand([&](const LandEvent& e) {
    events.push_back("land");
    impact = e.impactSpeed;
  });
  double apex = 0;
  double air = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    if (human.airborne()) {
      air += 1.0 / 60;
      apex = std::max(apex, human.position().y);
    }
  };
  Recorder r = simulate(world, 3, {{0.5, [](ProceduralHuman& h) { h.jump(); }}}, opts);
  LOCO_CHECK(events.size() == 2 && events[0] == "liftoff" && events[1] == "land");
  // Height v^2/2g and time 2v/g, with the margin of the liftoff frame fraction.
  LOCO_CHECK(std::abs(apex - (kV * kV) / (2 * kG)) < 0.04);
  LOCO_CHECK(std::abs(air - (2 * kV) / kG) < 0.04);
  LOCO_CHECK(std::abs(impact - kV) < 0.1);
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  LOCO_CHECK(human.jumpPhase() == JumpPhase::kGrounded);
  LOCO_CHECK(std::hypot(human.position().x, human.position().z) < 0.05);
  (void)unsubLiftoff;
  (void)unsubLand;
}

LOCO_TEST(ts_jump_running_distance) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  double takeoffZ = 0, landZ = 0;
  auto unsubLiftoff = human.onLiftoff([&](const LiftoffEvent&) { takeoffZ = human.position().z; });
  auto unsubLand = human.onLand([&](const LandEvent&) { landZ = human.position().z; });
  Recorder r = simulate(world, 6, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(3); }},
                                    {3, [](ProceduralHuman& h) { h.jump(); }}});
  // Distance = horizontal speed x time in the air (the profile's: running it
  // rises less than jumpSpeed).
  double flight = human.locomotion.jumping.profile.flight;
  double distance = std::abs(landZ - takeoffZ);
  LOCO_CHECK(std::abs(distance - 3 * flight) < 0.12);
  LOCO_CHECK(flight < (2 * kV) / kG);
  LOCO_CHECK(std::abs(human.speed() - 3) < 1e-6);
  LOCO_CHECK(r.hipDrop > -0.4);
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
  (void)unsubLiftoff;
  (void)unsubLand;
}

LOCO_TEST(ts_jump_crouched) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  Recorder r = simulate(world, 5, {{0, [](ProceduralHuman& h) { h.setTargetCrouch(1); }},
                                    {1.5, [](ProceduralHuman& h) { h.jump(); }}});
  LOCO_CHECK(human.jumpPhase() == JumpPhase::kGrounded);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  LOCO_CHECK(std::abs(human.crouch() - 1) < 1e-9);
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
}

LOCO_TEST(ts_jump_chaining) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  int lands = 0;
  auto unsubLand = human.onLand([&](const LandEvent&) { lands++; });
  std::vector<std::string> results;
  auto has = [&](const std::string& prefix) {
    for (const std::string& x : results) {
      if (x.rfind(prefix, 0) == 0) return true;
    }
    return false;
  };
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    JumpPhase phase = human.jumpPhase();
    if (phase == JumpPhase::kTakeoff && !has("TAKEOFF")) {
      results.push_back(std::string("TAKEOFF:") + (human.jump() ? "true" : "false"));
    }
    if (phase == JumpPhase::kAirborne && !has("AIRBORNE")) {
      results.push_back(std::string("AIRBORNE:") + (human.jump() ? "true" : "false"));
    }
    if (phase == JumpPhase::kLanding && lands == 1 && !has("LANDING")) {
      results.push_back(std::string("LANDING:") + (human.jump() ? "true" : "false"));
    }
  };
  simulate(world, 6, {{0.5, [](ProceduralHuman& h) { h.jump(); }}}, opts);
  LOCO_CHECK(results.size() == 3);
  if (results.size() == 3) {
    LOCO_CHECK(results[0] == "TAKEOFF:false");
    LOCO_CHECK(results[1] == "AIRBORNE:false");
    LOCO_CHECK(results[2] == "LANDING:true");
  }
  LOCO_CHECK(lands == 2);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  (void)unsubLand;
}

LOCO_TEST(ts_jump_custom_profile) {
  auto measure = [](std::optional<double> height) {
    World world = createWorld();
    ProceduralHuman& human = *world.human;
    LocomotionController& loco = human.locomotion;
    double apex = 0, crouch = 0, air = 0;
    double y0 = human.position().y;
    JumpProfileInput input;
    input.speed = 0;
    if (height) {
      JumpIntent intent;
      intent.height = *height;
      input.intent = intent;
    }
    JumpProfile profile = computeJumpProfile(defaultConfig(), input);
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      if (human.airborne()) {
        air += 1.0 / 60;
        apex = std::max(apex, human.position().y - y0);
      }
      if (human.jumpPhase() == JumpPhase::kTakeoff) crouch = std::min(crouch, loco.jumping.hipOffset());
    };
    simulate(world, 3,
             {{0.5, [profile](ProceduralHuman& h) {
                h.locomotion.jumping.request(std::numeric_limits<double>::quiet_NaN(), profile);
              }}},
             opts);
    return std::tuple<double, double, double>(apex, -crouch, air);
  };
  auto [lowApex, lowCrouch, lowAir] = measure(0.2);
  auto [refApex, refCrouch, refAir] = measure(std::nullopt);
  (void)refApex;
  (void)refAir;
  JumpProfileInput input;
  input.speed = 0;
  input.intent = intentHeight(0.2);
  JumpProfile p = computeJumpProfile(defaultConfig(), input);
  LOCO_CHECK(std::abs(lowApex - 0.2) < 0.03);
  LOCO_CHECK(std::abs(lowAir - p.flight) < 0.04);
  LOCO_CHECK(std::abs(lowCrouch - p.crouch) < 0.005 && lowCrouch < 0.6 * refCrouch);
}

LOCO_TEST(ts_jump_air_no_still) {
  struct Case {
    const char* name;
    std::optional<JumpIntent> intent;
    double speed;
  };
  const Case cases[] = {{"quieto", std::nullopt, 0},
                        {"alto", intentHeight(0.65), 0},
                        {"largo", intentDistance(1.5), 0},
                        {"caminando", std::nullopt, 1}};
  for (const Case& c : cases) {
    StandingJump sj = standingJump(c.intent, c.speed);
    const std::vector<JumpFrame>& frames = sj.frames;
    int liftoff = sj.liftoff, land = sj.land;
    LOCO_CHECK(liftoff >= 0);
    LOCO_CHECK(land > liftoff);
    if (liftoff < 0 || land <= liftoff) continue;
    std::vector<JumpFrame> air(frames.begin() + liftoff + 1, frames.begin() + land);
    std::vector<double> knees, trunks, footYs;
    for (const JumpFrame& f : air) {
      knees.push_back(f.knee);
      trunks.push_back(f.trunk);
      footYs.push_back(f.footY);
    }
    // Before: knees still up to 16 frames (the held tuck) and the trunk up
    // to 33 (no lean in the air).
    LOCO_CHECK(longestStill(knees, 0.1) <= 5);
    LOCO_CHECK(longestStill(trunks, 0.05) <= 10);
    // From standing (walking, one foot to the other, the legs go open:
    // see 'in motion').
    if (c.speed == 0) {
      size_t shortest = 0;
      for (size_t i = 0; i < air.size(); ++i) {
        if (air[i].leg < air[shortest].leg) shortest = i;
      }
      double share = static_cast<double>(shortest) / air.size();
      LOCO_CHECK(share > 0.28 && share < 0.65);
    }
    // Before: the foot jumped up to 0.26 m in one frame when its ray
    // reached the ground (high jump).
    double jerk = 0;
    for (size_t i = 2; i < footYs.size(); ++i) {
      jerk = std::max(jerk, std::abs(footYs[i] - 2 * footYs[i - 1] + footYs[i - 2]));
    }
    LOCO_CHECK(jerk < 0.06);
  }
}

LOCO_TEST(ts_jump_air_gaze_and_lean) {
  StandingJump sj = standingJump();
  const std::vector<JumpFrame>& frames = sj.frames;
  int liftoff = sj.liftoff, land = sj.land;
  LOCO_CHECK(liftoff >= 0 && land > liftoff);
  if (liftoff < 0 || land <= liftoff) return;
  double turned = frames[land - 1].head.angleTo(frames[liftoff].head) * 180 / M_PI;
  LOCO_CHECK(turned > 6);
  int top = (liftoff + land) / 2;
  LOCO_CHECK(frames[land - 1].trunk > frames[top].trunk + 2);
}

LOCO_TEST(ts_jump_landing_knees) {
  std::vector<StandingJump> cases;
  cases.push_back(standingJump(intentHeight(0.1), 0));
  cases.push_back(standingJump());
  cases.push_back(standingJump(intentDistance(1), 0, stepWorld()));
  struct Measured {
    double contact, peak, time, impact;
  };
  std::vector<Measured> measured;
  for (const StandingJump& sj : cases) {
    std::vector<JumpFrame> landed = landingFrames(sj.frames, sj.land);
    double peak = 0;
    for (const JumpFrame& f : landed) peak = std::max(peak, f.knee);
    measured.push_back({sj.frames[sj.land - 1].knee, peak, static_cast<double>(landed.size()) / 60,
                        sj.human->locomotion.jumping.impactSpeed});
  }
  // Falling vertically, 15-35 deg; forward (feet ahead, on the heel), a bit more.
  for (size_t i = 0; i < measured.size(); ++i) {
    LOCO_CHECK(measured[i].contact > 15 && measured[i].contact < (i < 2 ? 35 : 55));
  }
  LOCO_CHECK(measured[0].impact < measured[1].impact);
  LOCO_CHECK(measured[1].impact < measured[2].impact);
  LOCO_CHECK(measured[0].peak < measured[1].peak);
  LOCO_CHECK(measured[1].peak <= measured[2].peak + 1);
  LOCO_CHECK(measured[0].time < measured[1].time);
  LOCO_CHECK(measured[1].time < measured[2].time);
  // A little hop, 30-45 deg; the reference one (falls at ~3 m/s), 60-90 deg.
  LOCO_CHECK(measured[0].peak > 30 && measured[0].peak < 50);
  LOCO_CHECK(measured[1].peak > 60 && measured[1].peak < 90);
}

LOCO_TEST(ts_jump_landing_pitch) {
  auto pitchAt = [](std::optional<JumpIntent> intent) {
    StandingJump sj = standingJump(intent, 0);
    std::vector<JumpFrame> landed = landingFrames(sj.frames, sj.land);
    double flat = landed.back().pitch;
    return std::pair<double, double>(sj.frames[sj.land - 1].pitch - flat,
                                      sj.frames[sj.land + 12].pitch - flat);
  };
  auto up = pitchAt(intentHeight(0.5));
  auto far = pitchAt(intentDistance(1.5));
  LOCO_CHECK(up.first < -0.005);
  LOCO_CHECK(far.first > 0.005);
  LOCO_CHECK(std::abs(up.second) < 0.003 && std::abs(far.second) < 0.003);
}

LOCO_TEST(ts_jump_down_step) {
  StandingJump sj = standingJump(intentDistance(1), 0, stepWorld());
  JumpProfile p = sj.human->locomotion.jumping.profile;
  LOCO_CHECK(std::abs(p.rise + kStep) < 0.05);
  LOCO_CHECK(std::abs(static_cast<double>(sj.land - sj.liftoff) / 60 - p.flight) < 0.04);
  std::vector<JumpFrame> air(sj.frames.begin() + sj.liftoff + 1, sj.frames.begin() + sj.land);
  size_t shortest = 0;
  for (size_t i = 0; i < air.size(); ++i) {
    if (air[i].leg < air[shortest].leg) shortest = i;
  }
  double share = static_cast<double>(shortest) / air.size();
  LOCO_CHECK(share > 0.25 && share < 0.65);
  LOCO_CHECK(sj.summary.slip < 1e-6);
  LOCO_CHECK(sj.summary.stanceIK < 0.001);
}

LOCO_TEST(ts_jump_landing_arms) {
  StandingJump sj = standingJump();
  const std::vector<JumpFrame>& frames = sj.frames;
  std::vector<JumpFrame> landed = landingFrames(frames, sj.land);
  double before = frames[sj.land - 1].spread;
  double maxSpread = 0;
  for (const JumpFrame& f : landed) maxSpread = std::max(maxSpread, f.spread);
  LOCO_CHECK(maxSpread > before + 0.02);
  // Arm lag vs its target on landing (cross-correlation over the landing
  // frames only).
  std::vector<double> da, dt;
  for (size_t i = 1; i < landed.size(); ++i) {
    da.push_back(landed[i].arm - landed[i - 1].arm);
    dt.push_back(landed[i].target - landed[i - 1].target);
  }
  double best = -std::numeric_limits<double>::infinity();
  int lag = 0;
  for (int k = 0; k <= 8; ++k) {
    double c = 0;
    for (size_t i = 0; i + static_cast<size_t>(k) < da.size(); ++i) c += dt[i] * da[i + k];
    if (c > best) {
      best = c;
      lag = k;
    }
  }
  LOCO_CHECK(lag >= 2);
}

LOCO_TEST(ts_jump_running_takeoff_one_foot) {
  std::vector<std::string> results;
  for (int k = 0; k < 8; ++k) {
    World world = createWorld();
    ProceduralHuman& human = *world.human;
    std::string feet;
    double at = 3 + k * 0.04;
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      if (feet.empty() && human.jumpPhase() == JumpPhase::kAirborne) {
        feet = std::string(phaseName(human.footPhase(Side::kLeft))) + "/" +
               phaseName(human.footPhase(Side::kRight));
      }
    };
    simulate(world, 4.5, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(3); }},
                           {at, [](ProceduralHuman& h) { h.jump(); }}},
             opts);
    results.push_back(feet);
  }
  // Before, a request with both feet in the air took off from the air
  // (SWING/SWING): 4 of 12.
  for (const std::string& f : results) {
    LOCO_CHECK(f.find("PLANTED") != std::string::npos || f.find("LIFT") != std::string::npos);
  }
}

LOCO_TEST(ts_jump_moving_one_foot_to_other) {
  for (double speed : {1.0, 3.0}) {
    StandingJump sj = standingJump(std::nullopt, speed);
    const std::vector<JumpFrame>& frames = sj.frames;
    JumpFrame lift = frames[sj.liftoff];
    // At takeoff, one foot planted (the pushing one) and the other in the air.
    std::string leftFoot = lift.feet.substr(0, lift.feet.find('/'));
    std::string rightFoot = lift.feet.substr(lift.feet.find('/') + 1);
    auto plantedOrLift = [](const std::string& f) { return f == "PLANTED" || f == "LIFT"; };
    LOCO_CHECK((plantedOrLift(leftFoot) && rightFoot == "SWING") ||
               (leftFoot == "SWING" && plantedOrLift(rightFoot)));
    bool takeoffLeft = lift.feet.rfind("PLANTED", 0) == 0 || lift.feet.rfind("LIFT", 0) == 0;
    // In the air, the free foot ahead and the arm on its side behind:
    // not a mirror.
    JumpFrame mid = frames[(sj.liftoff + sj.land) / 2];
    double freeAhead = takeoffLeft ? -mid.ahead : mid.ahead;
    LOCO_CHECK(freeAhead > 0.3);
    double freeArm = takeoffLeft ? mid.armR : mid.arm;
    double pushArm = takeoffLeft ? mid.arm : mid.armR;
    LOCO_CHECK(pushArm > freeArm + 20);
    // Lands on the free foot and keeps going at its speed.
    JumpFrame touch = frames[sj.land];
    bool landsOnFree = takeoffLeft
                           ? (touch.feet.rfind("SWING", 0) == 0 || touch.feet.find("PLANTED") != std::string::npos)
                           : (touch.feet.rfind("PLANTED", 0) == 0 || touch.feet.find("SWING") != std::string::npos);
    LOCO_CHECK(landsOnFree);
    LOCO_CHECK(std::abs(sj.human->speed() - speed) < 0.05);
    LOCO_CHECK(sj.human->gaitMode() == GaitMode::kWalk);
    LOCO_CHECK(sj.summary.slip < 1e-6);
    LOCO_CHECK(sj.summary.stanceIK < 0.001);
  }
}

namespace {
// Left-right differences over a window of frames.
std::pair<double, double> sidesDiff(const std::vector<JumpFrame>& frames, int from, int to) {
  double arms = 0, knees = 0;
  for (int i = std::max(from, 0); i < to && i < static_cast<int>(frames.size()); ++i) {
    arms = std::max(arms, std::abs(frames[i].arm - frames[i].armR));
    knees = std::max(knees, std::abs(frames[i].kneeL - frames[i].kneeR));
  }
  return {arms, knees};
}
}  // namespace

LOCO_TEST(ts_jump_asymmetry) {
  StandingJump sj = standingJump();
  const std::vector<JumpFrame>& frames = sj.frames;
  // From the landing, how many frames one ankle stays more than 2 mm
  // above the other (the one that has not landed yet).
  int late = 0;
  while (sj.land + late < static_cast<int>(frames.size()) &&
         std::abs(frames[sj.land + late].footY - frames[sj.land + late].footYR) > 0.002) {
    ++late;
  }
  double gap = late / 60.0;
  LOCO_CHECK(gap >= 0.015 && gap <= 0.06);
  auto [arms, knees] = sidesDiff(frames, sj.liftoff - 20, sj.land + 20);
  LOCO_CHECK(arms > 2 && knees > 3);
}

LOCO_TEST(ts_jump_variation_mirror) {
  WorldOptions variation0;
  variation0.human.config = {{"variation", 0.0}};
  StandingJump still = standingJump(std::nullopt, 0, createWorld(variation0));
  auto [arms0, knees0] = sidesDiff(still.frames, still.liftoff - 20, still.land + 20);
  LOCO_CHECK(arms0 < 1e-3 && knees0 < 1e-3);
  StandingJump a = standingJump();
  StandingJump b = standingJump();
  LOCO_CHECK(a.frames.size() == b.frames.size());
  if (a.frames.size() == b.frames.size()) {
    bool same = true;
    for (size_t i = 0; i < a.frames.size(); ++i) {
      if (a.frames[i].knee != b.frames[i].knee) same = false;
    }
    LOCO_CHECK(same);
  }
  // Two jumps in a row by the same character: different.
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  std::vector<double> diffs;
  double arm = 0;
  auto unsubLiftoff = human.onLiftoff([&](const LiftoffEvent&) { arm = 0; });
  auto unsubLand = human.onLand([&](const LandEvent&) { diffs.push_back(arm); });
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    if (!human.airborne()) return;
    Landmarks m = humanLandmarks(human);
    Vec3 l = m.elbow[0] - m.shoulder[0];
    Vec3 r = m.elbow[1] - m.shoulder[1];
    arm = std::max(arm, std::abs(std::atan2(-l.z, -l.y) - std::atan2(-r.z, -r.y)) * 180 / M_PI);
  };
  simulate(world, 4, {{0.5, [](ProceduralHuman& h) { h.jump(); }},
                       {2, [](ProceduralHuman& h) { h.jump(); }}},
           opts);
  LOCO_CHECK(diffs.size() == 2);
  if (diffs.size() == 2) LOCO_CHECK(std::abs(diffs[0] - diffs[1]) > 0.5);
  (void)unsubLiftoff;
  (void)unsubLand;
}

LOCO_TEST(ts_jump_arms_overhead) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  Node* hand = human.rig.rightArm->hand;
  std::vector<double> lateral;
  std::vector<double> turns;
  std::optional<Quat> previous, rate;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    if (!human.airborne()) return;
    Landmarks m = humanLandmarks(human);
    lateral.push_back(std::abs(m.wrist[1].x - m.pelvis.x));
    Quat q;
    hand->getWorldQuaternion(q);
    if (previous) {
      Quat w = *previous;
      w.invert().premultiply(q);
      if (rate) turns.push_back(w.angleTo(*rate) * 180 / M_PI);
      rate = w;
    }
    previous = q;
  };
  simulate(world, 2, {{0.5, [](ProceduralHuman& h) { h.jump(intentHeight(0.65)); }}},
           opts);
  // Before, when the arm passed the horizontal the elbow hinge changed
  // sign: the hand went from ~28 to ~9 cm from the centre and back
  // (15-30 deg/frame^2 of shake).
  LOCO_CHECK(lateral.size() > 20);
  if (!lateral.empty()) {
    double minLateral = *std::min_element(lateral.begin(), lateral.end());
    LOCO_CHECK(minLateral > 0.7 * lateral[0]);
  }
  if (!turns.empty()) LOCO_CHECK(*std::max_element(turns.begin(), turns.end()) < 8);
}

LOCO_TEST(ts_jump_higher_more_bend) {
  auto measure = [](std::optional<double> height) {
    StandingJump sj = standingJump(height ? std::optional<JumpIntent>(intentHeight(*height)) : std::nullopt, 0);
    double knee = 0;
    for (const JumpFrame& f : sj.frames) {
      if (f.phase == JumpPhase::kTakeoff) knee = std::max(knee, f.knee);
    }
    double arm = 0;
    int from = std::max(0, sj.liftoff - 5);
    int to = std::min(static_cast<int>(sj.frames.size()), sj.liftoff + 10);
    for (int i = from; i < to; ++i) arm = std::max(arm, sj.frames[i].arm);
    return std::pair<double, double>(knee, arm);
  };
  auto [hopKnee, hopArm] = measure(0.1);
  auto [refKnee, refArm] = measure(std::nullopt);
  auto [highKnee, highArm] = measure(0.65);
  LOCO_CHECK(hopKnee + 10 < refKnee && refKnee < highKnee);
  LOCO_CHECK(hopArm + 30 < refArm && refArm < highArm);
  // A little hop, knees at ~30 deg (not a big crouch); the highest one,
  // above the head.
  LOCO_CHECK(hopKnee < 45 && highArm > 120);
}

LOCO_TEST(ts_jump_arms_pendulum) {
  StandingJump sj = standingJump();
  LOCO_CHECK(armLag(sj.frames, 10) >= 2);
  std::vector<double> da;
  for (size_t i = 1; i < sj.frames.size(); ++i) da.push_back(sj.frames[i].arm - sj.frames[i - 1].arm);
  double jerk = 0;
  for (size_t i = 1; i < da.size(); ++i) jerk = std::max(jerk, std::abs(da[i] - da[i - 1]));
  LOCO_CHECK(jerk < 8);
  LOCO_CHECK(sj.summary.slip < 1e-6);
  LOCO_CHECK(sj.summary.stanceIK < 0.001);
}

LOCO_TEST(ts_jump_long) {
  StandingJump sj = standingJump(intentDistance(1.5), 0);
  const std::vector<JumpFrame>& frames = sj.frames;
  std::vector<double> dz;
  for (size_t i = 1; i < frames.size(); ++i) dz.push_back((frames[i - 1].z - frames[i].z) * 60);
  double flight = frames[sj.liftoff].z - frames[sj.land].z;
  LOCO_CHECK(std::abs(flight - 1.5) < 0.25);
  // Before takeoff it already moves forward (pushing), and the speed
  // does not jump at once.
  LOCO_CHECK(dz[sj.liftoff - 2] > 1);
  double jump = 0;
  for (size_t i = 1; i < dz.size(); ++i) jump = std::max(jump, std::abs(dz[i] - dz[i - 1]));
  LOCO_CHECK(jump < 1.2);
  // On landing: both feet planted while braking, and it brakes in little space.
  std::vector<JumpFrame> landed;
  for (size_t i = sj.land + 1; i < frames.size(); ++i) {
    if (frames[i].phase == JumpPhase::kLanding) landed.push_back(frames[i]);
  }
  for (const JumpFrame& f : landed) LOCO_CHECK(f.feet == "PLANTED/PLANTED");
  double slide = frames[sj.land].z - frames.back().z;
  LOCO_CHECK(slide < 0.6);
  LOCO_CHECK(sj.human->jumpPhase() == JumpPhase::kGrounded);
  LOCO_CHECK(sj.human->speed() < 1e-3);
  LOCO_CHECK(sj.summary.slip < 1e-6);
  LOCO_CHECK(sj.summary.stanceIK < 0.001);
}

namespace {
// The Lab config that sat on the floor (test_03): tuck, sink and
// landing absorption 2-4x.
ConfigPatch extremeConfig() {
  return {{"jumpToeOff", 16.0}, {"jumpTuck", 0.955}, {"jumpLandingPrep", 0.875},
          {"landingAbsorb", 0.12}, {"maxLandingDip", 0.87}, {"landingTime", 1.92}};
}
}  // namespace

LOCO_TEST(ts_jump_extreme_knees) {
  WorldOptions options;
  options.human.config = extremeConfig();
  StandingJump sj = standingJump(std::nullopt, 0, createWorld(options));
  double air = 0;
  for (int i = 0; i < sj.land; ++i) {
    if (sj.frames[i].phase == JumpPhase::kAirborne) air = std::max(air, sj.frames[i].knee);
  }
  std::vector<JumpFrame> landed = landingFrames(sj.frames, sj.land);
  double knee = 0, leg = 1;
  for (const JumpFrame& f : landed) {
    knee = std::max(knee, f.knee);
    leg = std::min(leg, f.leg);
  }
  LOCO_CHECK(air < 130);
  LOCO_CHECK(knee < 115 && leg > 0.55);
}

LOCO_TEST(ts_jump_extreme_keep_walking) {
  WorldOptions options;
  options.human.config = extremeConfig();
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  double landing = 0, low = 1;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    if (human.jumpPhase() != JumpPhase::kLanding) return;
    landing += 1.0 / 60;
    Landmarks m = humanLandmarks(human);
    low = std::min(low, (m.pelvis.distanceTo(m.ankle[0]) + m.pelvis.distanceTo(m.ankle[1])) /
                            (2 * human.legLength));
  };
  simulate(world, 4, {{0.5, [](ProceduralHuman& h) { h.jump(); }},
                       {0.9, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}},
           opts);
  LOCO_CHECK(landing > 0.3 && landing < 0.75);
  LOCO_CHECK(low > 0.55);
  LOCO_CHECK(human.speed() > 0.5);
}
