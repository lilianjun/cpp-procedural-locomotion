// Port of tests/touch.test.ts.
//
// Adaptations (TouchController internals are private in C++):
// - `palm()` / `palmNormal()` read `locomotion.touch.hands[side]
//   .palmLocal/fingerLocal/palmLength/palmThickness`. Those are
//   computed by `createHand` from the rest pose and are pose-invariant
//   (the fingers are rigid with the hand bone), so they are recomputed
//   here, right after createWorld, by the same algorithm; the palm
//   centre then equals the contact point (the controller's
//   `hand.point`), which is also used where the TS reads it.
// - `hands[side].object` (which surface is touched, in the
//   stairs-railing test) is replaced by the distance from the touch
//   point to the rail's centre line: the rail is the only part within
//   6 cm of it (mid-rail 0.5 m below, pillar off its ends, posts below
//   it).
// - The TS surfaces are THREE meshes passed as `human.touchables =
//   [mesh, ...]`; C++ uses a CompositeSurfaceDetector (analytic boxes
//   and cylinders) via `setTouchables`. The sloped stair rail needs a
//   pitch about X (added to the helper for this test).
// - `human.touchSlide` / `human.autoTouch` are `setTouchSlide` /
//   `setAutoTouch`; `setConfig` returns bool instead of throwing.
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "helpers/node_utils.h"
#include "helpers/sim.h"
#include "helpers/surface.h"
#include "helpers/terrains.h"
#include "loco/config.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const Vec3 UP(0, 1, 0);

std::string phaseName(TouchPhase p) {
  switch (p) {
    case TouchPhase::kNone: return "none";
    case TouchPhase::kReach: return "reach";
    case TouchPhase::kContact: return "contact";
    case TouchPhase::kRelease: return "release";
  }
  return "?";
}

Vec3 worldPos(Node* b) {
  Vec3 out;
  b->getWorldPosition(out);
  return out;
}

Quat worldQuat(Node* b) {
  Quat out;
  b->getWorldQuaternion(out);
  return out;
}

// Hand at rest: lengths and axes of the palm (port of `createHand` in
// TouchController.ts; the controller computes the same from the rest
// pose at construction, and the values are pose-invariant, so they are
// measured here right after createWorld).
struct PalmGeometry {
  Vec3 fingerLocal;    // direction of the fingers, in the hand's local space
  Vec3 palmLocal;      // normal of the palm (toward the palm side), in the hand's local space
  double palmLength = 0;     // wrist -> centre of the palm (m)
  double palmThickness = 0;  // half the thickness of the hand (m)
};

PalmGeometry palmGeometry(ProceduralHuman& human, Side side) {
  const ArmBones& arm = side == Side::kLeft ? *human.rig.leftArm : *human.rig.rightArm;
  Vec3 shoulder = worldPos(arm.upperArm), elbow = worldPos(arm.forearm), wrist = worldPos(arm.hand);
  double armLength = shoulder.distanceTo(elbow) + elbow.distanceTo(wrist);
  std::vector<Vec3> bases;
  Vec3 middlePos;
  bool hasMiddle = false;
  if (arm.fingers.has_value()) {
    const FingerBones& fingers = *arm.fingers;
    const FingerName order[4] = {FingerName::kIndex, FingerName::kMiddle, FingerName::kRing, FingerName::kPinky};
    for (FingerName name : order) {
      const std::vector<Bone*>& chain = fingers.fingers[static_cast<int>(name)];
      if (!chain.empty()) {
        bases.push_back(worldPos(chain[0]));
        if (name == FingerName::kMiddle) {
          middlePos = bases.back();
          hasMiddle = true;
        }
      }
    }
  }
  double sign = side == Side::kRight ? 1 : -1;
  Vec3 along, palm;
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
    if (sign > 0) {
      palm.crossVectors(lateral, along);
    } else {
      palm.crossVectors(along, lateral);
    }
  } else {
    // Without fingers: the hand follows the forearm and the palm faces
    // down in the rest pose (T or A).
    along.copy(wrist).sub(elbow).normalize();
    knuckles = 0.17 * armLength;
    palm.set(0, -1, 0).addScaledVector(along, along.y);
  }
  palm.addScaledVector(along, -palm.dot(along)).normalize();
  Quat inverse = worldQuat(arm.hand);
  inverse.invert();
  PalmGeometry g;
  g.fingerLocal.copy(along).applyQuaternion(inverse);
  g.palmLocal.copy(palm).applyQuaternion(inverse);
  g.palmLength = 0.55 * knuckles;
  g.palmThickness = 0.025 * armLength;
  return g;
}

// Centre of the palm (world) and its normal, as the controller measures
// them. During contact the centre is the contact point.
struct Palm {
  Vec3 center;
  Vec3 normal;
};

Palm palm(ProceduralHuman& human, Side side, const PalmGeometry& g) {
  const ArmBones& arm = side == Side::kLeft ? *human.rig.leftArm : *human.rig.rightArm;
  Quat q = worldQuat(arm.hand);
  Palm p;
  p.normal.copy(g.palmLocal).applyQuaternion(q);
  Vec3 finger = g.fingerLocal;
  finger.applyQuaternion(q);
  p.center.copy(worldPos(arm.hand)).addScaledVector(finger, g.palmLength).addScaledVector(p.normal, g.palmThickness);
  return p;
}

Vec3 palmNormal(ProceduralHuman& human, Side side, const PalmGeometry& g) {
  return palm(human, side, g).normal;
}

enum class SurfaceKind { kColumn, kWall, kRailing };

// Puts a column (a 15 cm radius cylinder), a wall (8 m along the path)
// or a railing (an 8 x 6 cm bar 1 m high) on one side of the path,
// `lateral` m from the character's centre, and makes it touchable.
// Measurements of the reference character (x `s`).
// Returns the surface's centre (for a column, its axis).
Vec3 addSurface(World& world, CompositeSurfaceDetector& detector, SurfaceKind kind, Side side, double lateral,
                double ahead, double s = 1) {
  ProceduralHuman& human = *world.human;
  Vec3 forward = human.locomotion.body.state.forward;
  Vec3 out = forward;  // cross() mutates in place: copy first
  out.cross(UP);
  if (side == Side::kLeft) out.multiplyScalar(-1);
  Vec3 center = human.position() + forward * (ahead * s) + out * (lateral * s);
  double yaw = std::atan2(forward.x, forward.z);
  if (kind == SurfaceKind::kColumn) {
    center.y = 1.25 * s;
    detector.addCylinder(center, 0.15 * s, 2.5 * s);
  } else if (kind == SurfaceKind::kWall) {
    center.y = 1.25 * s;
    detector.addBox(center, Vec3(0.2 * s, 2.5 * s, 8 * s), yaw);
  } else {
    center.y = 1 * s;
    detector.addBox(center, Vec3(0.08 * s, 0.06 * s, 8 * s), yaw);
  }
  human.setTouchables(&detector);
  return center;
}

struct TouchEvent_ {
  Side side;
  Vec3 point;
};

struct TouchRun {
  std::vector<TouchEvent_> touches;
  double drift = 0;           // what the resting wrist moves (m) and how far the palm centre separates from the surface (m)
  double palmGap = 0;
  double contactDistance = 0;  // what the body walks with the hand resting (m)
  double palmFacing = -1;      // palm . normal of the surface rested on (-1 = the palm faces the surface)
  double jerk = 0;             // largest angular acceleration of arm, forearm or hand (deg/frame^2)
  std::vector<std::string> phases;  // phases the touching hand went through
};

// Walks at `speed` m/s and records the gesture (with `surface`, also
// how far the palm separates from it).
TouchRun walkPast(World& world, double speed, double seconds = 7,
                  const std::function<Vec3(const Vec3&)>& normalFn = nullptr,
                  CompositeSurfaceDetector* surface = nullptr) {
  ProceduralHuman& human = *world.human;
  TouchRun run;
  std::optional<Vec3> contactStart;
  human.onTouch([&](const TouchEvent& e) { run.touches.push_back({e.side, e.point}); });
  struct Prev {
    std::array<Quat, 3> q;
    std::array<double, 3> w = {0, 0, 0};
    bool hasW = false;
    TouchPhase phase = TouchPhase::kNone;
    std::optional<Vec3> contact;
  };
  std::array<Prev, 2> previous;
  std::array<PalmGeometry, 2> geoms = {palmGeometry(human, Side::kLeft), palmGeometry(human, Side::kRight)};
  SimulateOptions opts;
  opts.onFrame = [&](double t) {
    for (Side side : kSides) {
      const ArmBones& arm = side == Side::kLeft ? *human.rig.leftArm : *human.rig.rightArm;
      Prev& p = previous[sideIndex(side)];
      TouchPhase phase = human.touchPhase(side);
      if (phase != p.phase) {
        if (run.phases.empty() || run.phases.back() != phaseName(phase)) run.phases.push_back(phaseName(phase));
        p.phase = phase;
      }
      Node* bones[3] = {arm.upperArm, arm.forearm, arm.hand};
      std::array<Quat, 3> qs;
      std::array<double, 3> w;
      for (int i = 0; i < 3; i++) {
        qs[i] = worldQuat(bones[i]);
        w[i] = p.hasW ? 2 * std::acos(std::min(1.0, std::abs(qs[i].dot(p.q[i])))) * (180 / M_PI) : 0;
      }
      if (p.hasW && t > 0.3) {
        for (int i = 0; i < 3; i++) run.jerk = std::max(run.jerk, std::abs(w[i] - p.w[i]));
      }
      p.q = qs;
      p.w = w;
      p.hasW = true;
      Vec3 wrist = worldPos(arm.hand);
      if (phase == TouchPhase::kContact) {
        if (p.contact.has_value()) {
          run.drift = std::max(run.drift, wrist.distanceTo(*p.contact));
        } else {
          p.contact = wrist;
        }
        if (!contactStart.has_value()) contactStart = human.position();
        run.contactDistance =
            std::max(run.contactDistance, horizontalDistance(human.position(), *contactStart));
        if (surface) {
          Palm pm = palm(human, side, geoms[sideIndex(side)]);
          Vec3 origin = pm.center - pm.normal * 0.2;
          SurfaceHit hit;
          bool ok = surface->cast(origin, pm.normal, 10, hit);
          run.palmGap = std::max(run.palmGap, ok ? std::abs(hit.distance - 0.2) : 1.0);
        }
        if (!run.touches.empty() && normalFn) {
          run.palmFacing = std::max(run.palmFacing,
                                    palmNormal(human, side, geoms[sideIndex(side)]).dot(normalFn(run.touches.back().point)));
        }
      } else {
        p.contact = std::nullopt;
      }
    }
  };
  simulate(world, seconds, {{0, [speed](ProceduralHuman& h) { h.setTargetSpeed(speed); }}}, opts);
  return run;
}

World touchWorld(ConfigPatch config = {}) {
  WorldOptions options;
  options.human.config = config;
  return createWorld(options);
}
}  // namespace

LOCO_TEST(ts_touch_column) {
  for (Side side : kSides) {
    World world = touchWorld({{"variation", 0.0}});
    CompositeSurfaceDetector detector;
    Vec3 column = addSurface(world, detector, SurfaceKind::kColumn, side, 0.6, 3);
    // Normal of the surface at the point touched: from the column's
    // axis outward.
    TouchRun run = walkPast(world, 1.2, 7, [column](const Vec3& point) {
      Vec3 n = point - column;
      n.y = 0;
      return n.normalize();
    });
    LOCO_CHECK(run.touches.size() == 1);
    LOCO_CHECK(run.touches[0].side == side);
    LOCO_CHECK(run.phases == std::vector<std::string>({"reach", "contact", "release", "none"}));
    // Very curved: it does not slide it (it touches it and lets go as
    // it passes); the resting hand does not move, with the palm toward
    // the column.
    LOCO_CHECK(run.drift < 0.001);
    LOCO_CHECK(run.palmFacing < -0.85);
    // The arm goes from swinging to the gesture and back without jerks
    // (walking without touching: ~0.4 deg/frame^2).
    LOCO_CHECK(run.jerk < 2);
    Vec3 point = run.touches[0].point;
    Vec3 radial = point - column;
    radial.y = 0;
    LOCO_CHECK(std::abs(radial.length() - 0.15) < 0.01);
  }
}

LOCO_TEST(ts_touch_wall_speeds) {
  for (double speed : {0.8, 1.2, 1.5}) {
    World world = touchWorld({{"variation", 0.0}});
    CompositeSurfaceDetector detector;
    addSurface(world, detector, SurfaceKind::kWall, Side::kRight, 0.65, 5);  // from 1 to 9 m
    TouchRun run = walkPast(world, speed, 9.5 / speed + 1, nullptr, &detector);
    LOCO_CHECK(run.touches.size() == 1);
    LOCO_CHECK(run.phases == std::vector<std::string>({"reach", "contact", "release", "none"}));
    // Resting almost the whole wall (it starts touching it around
    // 1.5 m), stuck to it, and lets go when it ends.
    LOCO_CHECK(run.contactDistance > 6.5);
    LOCO_CHECK(run.palmGap < 0.003);
    LOCO_CHECK(run.jerk < 2.5);
  }
}

LOCO_TEST(ts_touch_repeated_movetos) {
  // Before, it only touched it the first time: the object already
  // touched is not repeated while it stays in view, and walking
  // beside it it did not lose sight of it. Stopping and walking again
  // is another pass.
  World world = createWorld();
  CompositeSurfaceDetector detector;
  addSurface(world, detector, SurfaceKind::kWall, Side::kRight, 0.65, 3);
  int touches = 0;
  world.human->onTouch([&](const TouchEvent&) { ++touches; });
  simulate(world, 12,
           {{0, [](ProceduralHuman& h) { h.moveTo(Vec3(0, 0, -1.5)); }},
            {4, [](ProceduralHuman& h) { h.moveTo(Vec3(0, 0, -3)); }},
            {8, [](ProceduralHuman& h) { h.moveTo(Vec3(0, 0, -4.5)); }}});
  LOCO_CHECK(touches == 3);
}

LOCO_TEST(ts_touch_no_slide) {
  World world = touchWorld({{"variation", 0.0}});
  CompositeSurfaceDetector detector;
  addSurface(world, detector, SurfaceKind::kWall, Side::kRight, 0.65, 5);
  world.human->setTouchSlide(false);
  TouchRun run = walkPast(world, 1.2, 7);
  LOCO_CHECK(run.touches.size() == 1);
  LOCO_CHECK(run.contactDistance < 0.5);
  LOCO_CHECK(run.drift < 0.001 && run.jerk < 2);
}

LOCO_TEST(ts_touch_hold_time) {
  // Before, the search discarded what the arm would not reach within
  // touchHoldTime: walking, everything.
  for (auto [kind, distance] : {std::pair<SurfaceKind, double>{SurfaceKind::kColumn, 0.6},
                                {SurfaceKind::kWall, 0.65}}) {
    World world = touchWorld({{"variation", 0.0}, {"touchHoldTime", 5.0}});
    CompositeSurfaceDetector detector;
    addSurface(world, detector, kind, Side::kRight, distance, kind == SurfaceKind::kWall ? 5 : 3);
    TouchRun run = walkPast(world, 1.2, 7);
    LOCO_CHECK(run.touches.size() == 1);
  }
}

LOCO_TEST(ts_touch_pilaster) {
  World world = touchWorld({{"variation", 0.0}});
  ProceduralHuman& human = *world.human;
  Vec3 start = human.position();
  Vec3 forward = human.locomotion.body.state.forward;
  CompositeSurfaceDetector detector;
  Vec3 wall = addSurface(world, detector, SurfaceKind::kWall, Side::kRight, 0.65, 5);  // from 1 to 9 m, the face at 0.55 m
  // A pilaster sticking 4 cm out of the wall, from 4.85 to 5.15 m.
  // (Same centre as the wall, 0.28 wide instead of 0.2: its face is
  // at 0.51 m.)
  detector.addBox(wall, Vec3(0.28, 2.5, 0.3), std::atan2(forward.x, forward.z));
  human.setTouchables(&detector);
  Vec3 out = forward;  // cross() mutates in place: copy first
  out.cross(UP);
  PalmGeometry geom = palmGeometry(human, Side::kRight);
  // Each rest: how far the hand gets (m forward) and how much its
  // distance to the path changes (m).
  struct Contact {
    double reach = -std::numeric_limits<double>::infinity();
    double minLateral = std::numeric_limits<double>::infinity();
    double maxLateral = -std::numeric_limits<double>::infinity();
  };
  std::vector<Contact> contacts;
  bool wasContact = false;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    bool contact = human.touchPhase(Side::kRight) == TouchPhase::kContact;
    if (contact) {
      // The palm centre is the contact point.
      Vec3 point = palm(human, Side::kRight, geom).center;
      Vec3 offset = point - start;
      double lateral = offset.dot(out);
      if (!wasContact) contacts.push_back(Contact());
      Contact& c = contacts.back();
      c.reach = std::max(c.reach, offset.dot(forward));
      c.minLateral = std::min(c.minLateral, lateral);
      c.maxLateral = std::max(c.maxLateral, lateral);
    }
    wasContact = contact;
  };
  simulate(world, 9, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1.2); }}}, opts);
  LOCO_CHECK(!contacts.empty());
  // The first rest, on the wall: it lets go before the hand reaches
  // the pilaster.
  LOCO_CHECK(contacts[0].reach < 4.8);
  // No rest goes from the wall to the pilaster or back (the hand would
  // go over the bump).
  for (const Contact& c : contacts) LOCO_CHECK(c.maxLateral - c.minLateral < 0.01);
  // Past the pilaster, it rests on the wall again (its face, at
  // 0.55 m; the pilaster's, at 0.51 m).
  bool after = false;
  for (const Contact& c : contacts) {
    if (c.reach > 5.5 && c.minLateral > 0.53) after = true;
  }
  LOCO_CHECK(after);
}

LOCO_TEST(ts_touch_railing) {
  World world = touchWorld({{"variation", 0.0}});
  CompositeSurfaceDetector detector;
  addSurface(world, detector, SurfaceKind::kRailing, Side::kLeft, 0.45, 5);
  TouchRun run = walkPast(world, 1.2, 7, [](const Vec3&) { return UP; }, &detector);
  LOCO_CHECK(run.touches.size() == 1);
  LOCO_CHECK(std::abs(run.touches[0].point.y - 1.03) < 0.01);
  LOCO_CHECK(run.palmFacing < -0.85);
  LOCO_CHECK(run.contactDistance > 5);
  LOCO_CHECK(run.palmGap < 0.003);
  LOCO_CHECK(run.jerk < 2.5);
}

LOCO_TEST(ts_touch_stairs_railing) {
  // At the foot or, with the gesture switched on at 2.5 s, halfway up
  // (the hand was busy): there the shoulder rises while the hand goes
  // to the railing, and the railing on a slope is not the vertical of
  // the palm.
  for (auto [from, minimum] : {std::pair<double, double>{0, 1.5}, {2.5, 1.0}}) {
    // A 17 x 28 cm staircase toward -Z (where the character looks)
    // and a landing; to the right, the railing 1 m above the edges of
    // the steps, with an intermediate handrail, three posts and a
    // pillar at the foot.
    const double rise = 0.17, stairRun = 0.28;
    const int count = 8;
    const double start = 1.5;
    WorldOptions options;
    options.human.config = {{"variation", 0.0}};
    options.buildTerrain = [&](Terrain& g) {
      auto block = [&](double height, double z0, double z1) {
        g.addBox(Vec3(0, height / 2, (z0 + z1) / 2), Vec3(1.2, height, z0 - z1));
      };
      for (int i = 0; i < count - 1; i++) {
        block(rise * (i + 1), -start - stairRun * i, -start - stairRun * (i + 1));
      }
      block(rise * count, -start - stairRun * (count - 1), -start - stairRun * (count - 1) - 8);
    };
    World world = createWorld(options);
    ProceduralHuman& human = *world.human;
    const double x = 0.45;
    const double z0 = -start, z1 = -start - stairRun * (count - 1);
    const double y0 = rise, y1 = rise * count;
    const double length = std::hypot(z1 - z0, y1 - y0);
    CompositeSurfaceDetector detector;
    const double tilt = std::atan2(y1 - y0, z0 - z1);  // rises toward -Z
    detector.addBox(Vec3(x, (y0 + y1) / 2 + 1, (z0 + z1) / 2), Vec3(0.05, 0.05, length), 0, tilt);
    detector.addBox(Vec3(x, (y0 + y1) / 2 + 0.5, (z0 + z1) / 2), Vec3(0.05, 0.025, length), 0, tilt);
    for (double t : {0.0, 0.5, 1.0}) {
      detector.addBox(Vec3(x, y0 + (y1 - y0) * t - rise + (1 + rise) / 2, z0 + (z1 - z0) * t),
                      Vec3(0.04, 1 + rise, 0.04));
    }
    detector.addBox(Vec3(x + 0.05, 0.55, z0 + 0.15), Vec3(0.18, 1.1, 0.18));
    human.setTouchables(&detector);
    // The rail's centre line (for the identity check: `hands[side]
    // .object` is private in C++, so a touch point counts as the rail
    // only if it lies on this line).
    Vec3 railA(x, y0 + 1, z0), railB(x, y1 + 1, z1);
    auto distToRail = [&](const Vec3& p) {
      Vec3 ab = railB - railA, ap = p - railA;
      double t = std::max(0.0, std::min(1.0, ap.dot(ab) / ab.dot(ab)));
      return (railA + ab * t).distanceTo(p);
    };
    PalmGeometry geom = palmGeometry(human, Side::kRight);
    double onRail = 0;
    std::optional<Vec3> contactStart;
    std::vector<Vec3> touched;
    human.onTouch([&](const TouchEvent& e) { touched.push_back(e.point); });
    human.setAutoTouch(from == 0);
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      // Resting with the palm centre on the rail line.
      bool resting = human.touchPhase(Side::kRight) == TouchPhase::kContact &&
                     distToRail(palm(human, Side::kRight, geom).center) < 0.06;
      if (resting) {
        if (!contactStart.has_value()) contactStart = human.position();
        onRail = std::max(onRail, horizontalDistance(human.position(), *contactStart));
      } else {
        contactStart = std::nullopt;
      }
    };
    simulate(world, 8,
             {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
              {from, [](ProceduralHuman& h) { h.setAutoTouch(true); }}},
             opts);
    // Only the railing (not the pillar head, the side of the handrail
    // or a post), and up to the top (the stretch is 1.96 m
    // horizontally).
    LOCO_CHECK(!touched.empty());
    for (Vec3 p : touched) LOCO_CHECK(distToRail(p) < 0.06);
    LOCO_CHECK(onRail > minimum);
  }
}

LOCO_TEST(ts_touch_no_touch) {
  World far = touchWorld({{"variation", 0.0}});
  CompositeSurfaceDetector farDetector;
  addSurface(far, farDetector, SurfaceKind::kColumn, Side::kRight, 1.2, 3);
  LOCO_CHECK(walkPast(far, 1.2).touches.empty());

  World running = touchWorld({{"variation", 0.0}});
  CompositeSurfaceDetector runDetector;
  addSurface(running, runDetector, SurfaceKind::kWall, Side::kRight, 0.65, 8);
  LOCO_CHECK(walkPast(running, 3.5, 4).touches.empty());

  World off = touchWorld({{"variation", 0.0}});
  CompositeSurfaceDetector offDetector;
  addSurface(off, offDetector, SurfaceKind::kColumn, Side::kRight, 0.6, 3);
  off.human->setAutoTouch(false);
  LOCO_CHECK(walkPast(off, 1.2).touches.empty());
}

LOCO_TEST(ts_touch_scale) {
  // Parameters with metres in their units that are not lengths (from
  // test_ts_scale.cpp), plus the per-acceleration ones, divided by the
  // scale (TS: SPEED_PARAMS + ACCELERATION_PARAMS + PER_ACCELERATION_PARAMS).
  auto scaledConfig = [](double s) {
    const ProceduralHumanConfig& d = defaultConfig();
    ConfigPatch patch = {{"variation", 0.0},
                         {"walkSpeed", d.walkSpeed * s},
                         {"runSpeed", d.runSpeed * s},
                         {"jogSpeed", d.jogSpeed * s},
                         {"runStartSpeed", d.runStartSpeed * s},
                         {"runTransition", d.runTransition * s},
                         {"crouchMaxSpeed", d.crouchMaxSpeed * s},
                         {"narrowMaxSpeed", d.narrowMaxSpeed * s},
                         {"ledgeMaxSpeed", d.ledgeMaxSpeed * s},
                         {"jumpSpeed", d.jumpSpeed * s},
                         {"acceleration", d.acceleration * s},
                         {"deceleration", d.deceleration * s},
                         {"gravity", d.gravity * s},
                         {"maxLateralAcceleration", d.maxLateralAcceleration * s},
                         {"leanPerAcceleration", d.leanPerAcceleration / s},
                         {"armInertia", d.armInertia / s},
                         {"trunkInertia", d.trunkInertia / s},
                         {"headInertia", d.headInertia / s}};
    return patch;
  };
  auto wrist = [&](double s) {
    WorldOptions options;
    options.modelScale = s;
    options.terrainScale = s;
    options.human.speedScale = "off";
    options.human.config = scaledConfig(s);
    World world = createWorld(options);
    CompositeSurfaceDetector detector;
    addSurface(world, detector, SurfaceKind::kWall, Side::kRight, 0.65, 5, s);
    std::vector<std::array<double, 3>> frames;
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      Vec3 p = worldPos(world.human->rig.rightArm->hand);
      frames.push_back({p.x / s, p.y / s, p.z / s});
    };
    simulate(world, 6, {{0, [s](ProceduralHuman& h) { h.setTargetSpeed(1.2 * s); }}}, opts);
    return frames;
  };
  std::vector<std::array<double, 3>> a = wrist(1), b = wrist(0.6);
  LOCO_CHECK(a.size() == b.size());
  double max = 0;
  for (size_t i = 0; i < a.size() && i < b.size(); i++) {
    for (int j = 0; j < 3; j++) max = std::max(max, std::abs(a[i][j] - b[i][j]));
  }
  LOCO_CHECK(max < 1e-4);
}

// Walks two turns with followPath around a cylindrical surface of
// `radius` (at `walk` m from its axis, in the `turn` direction, ±1),
// with touchCurveRadius `curve`, and measures the touch while going
// around it.
struct WalkAroundResult {
  int touches = 0;
  double contact = 0;  // fraction of the turn with the hand resting
  double jerk = 0;
  double palmGap = 0;
  double palmFacing = -1;
  double handPath = 0, bodyPath = 0, rootRadius = 0;
};

WalkAroundResult walkAround(double radius, double walk, double turn, double curve) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  CompositeSurfaceDetector detector;
  detector.addCylinder(Vec3(0, 1.5, -3), radius, 3);
  human.setTouchables(&detector);
  human.setConfig({{"touchCurveRadius", curve}});
  std::vector<Vec3> points;
  for (int k = 0; k <= 64; k++) {
    double a = M_PI / 2 + turn * (k / 32.0) * 2 * M_PI;
    points.push_back(Vec3(std::cos(a) * walk, 0, -3 + std::sin(a) * walk));
  }
  WalkAroundResult result;
  std::array<PalmGeometry, 2> geoms = {palmGeometry(human, Side::kLeft), palmGeometry(human, Side::kRight)};
  human.onTouch([&](const TouchEvent&) { ++result.touches; });
  struct Prev {
    std::array<Quat, 3> q;
    std::array<double, 3> w = {0, 0, 0};
    bool hasW = false;
  };
  std::array<Prev, 2> previous;
  int circling = 0;
  std::optional<Vec3> lastHand, lastBody;
  SimulateOptions opts;
  opts.onFrame = [&](double t) {
    double fromAxis = std::hypot(human.position().x, human.position().z + 3);
    // Going around it: on the circle, still with a target, and past
    // the approach.
    bool around = human.moveTarget() != nullptr && fromAxis < walk + 0.1 && t > 4;
    if (around) {
      ++circling;
      result.rootRadius += fromAxis;
    }
    for (Side side : kSides) {
      const ArmBones& arm = side == Side::kLeft ? *human.rig.leftArm : *human.rig.rightArm;
      Prev& p = previous[sideIndex(side)];
      Node* bones[3] = {arm.upperArm, arm.forearm, arm.hand};
      std::array<Quat, 3> qs;
      std::array<double, 3> w;
      for (int i = 0; i < 3; i++) {
        qs[i] = worldQuat(bones[i]);
        w[i] = p.hasW ? 2 * std::acos(std::min(1.0, std::abs(qs[i].dot(p.q[i])))) * (180 / M_PI) : 0;
      }
      if (p.hasW && t > 0.3) {
        for (int i = 0; i < 3; i++) result.jerk = std::max(result.jerk, std::abs(w[i] - p.w[i]));
      }
      p.q = qs;
      p.w = w;
      p.hasW = true;
      if (human.touchPhase(side) != TouchPhase::kContact) continue;
      Palm pm = palm(human, side, geoms[sideIndex(side)]);
      Vec3 origin = pm.center - pm.normal * 0.2;
      SurfaceHit hit;
      bool ok = detector.cast(origin, pm.normal, 10, hit);
      result.palmGap = std::max(result.palmGap, ok ? std::abs(hit.distance - 0.2) : 1.0);
      Vec3 radial(pm.center.x, 0, pm.center.z + 3);
      result.palmFacing = std::max(result.palmFacing, pm.normal.dot(radial.normalize()));
      if (!around) continue;
      ++result.contact;
      if (lastHand.has_value()) result.handPath += pm.center.distanceTo(*lastHand);
      if (lastBody.has_value()) result.bodyPath += human.position().distanceTo(*lastBody);
      lastHand = pm.center;
      lastBody = human.position();
    }
  };
  simulate(world, 20, {{0, [points](ProceduralHuman& h) { h.followPath(points); }}}, opts);
  result.contact /= std::max(circling, 1);
  result.rootRadius /= std::max(circling, 1);
  return result;
}

LOCO_TEST(ts_touch_walk_around) {
  // A 10 cm trunk, a 30 cm column and a 1.5 m radius curved wall, both
  // ways, with the root about 55 cm from the surface.
  for (auto [radius, walk] : {std::pair<double, double>{0.1, 0.7}, {0.3, 0.9}, {1.5, 2.05}}) {
    for (double turn : {1.0, -1.0}) {
      WalkAroundResult r = walkAround(radius, walk, turn, 0.05);
      LOCO_CHECK(r.contact > 0.75);
      LOCO_CHECK(r.palmGap < 0.01);
      LOCO_CHECK(r.palmFacing < -0.9);
      LOCO_CHECK(r.jerk < 2.5);
      // Inside the curve, the hand travels less than the body: what
      // the surface radius gives between the root radius (the inside
      // shoulder goes a little closer).
      double expected = radius / r.rootRadius;
      double ratio = r.handPath / r.bodyPath;
      LOCO_CHECK(std::abs(ratio - expected) < 0.06);
    }
  }
}

LOCO_TEST(ts_touch_no_curve_radius) {
  WalkAroundResult r = walkAround(0.3, 0.9, 1, 0);
  LOCO_CHECK(r.contact < 0.1);
}

LOCO_TEST(ts_touch_curved_wall_arc) {
  // An arc of ~150° at 55 cm from a 2.5 m radius wall, then standing
  // beside it for 6 s.
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  CompositeSurfaceDetector detector;
  detector.addCylinder(Vec3(0, 1.5, -3), 2.5, 3);
  human.setTouchables(&detector);
  human.setConfig({{"touchCurveRadius", 0.05}});
  std::vector<Vec3> points;
  for (int k = 0; k <= 24; k++) {
    double angle = M_PI / 2 + (k / 24.0) * 2.6;
    points.push_back(Vec3(std::cos(angle) * 3.05, 0, -3 + std::sin(angle) * 3.05));
  }
  int touches = 0, stillTouches = 0;
  human.onTouch([&](const TouchEvent&) {
    ++touches;
    if (human.moveTarget() == nullptr) ++stillTouches;
  });
  simulate(world, 18, {{0, [points](ProceduralHuman& h) { h.followPath(points); }}});
  LOCO_CHECK(touches >= 1);
  LOCO_CHECK(stillTouches <= 1);
}

LOCO_TEST(ts_touch_curve_radius_negative) {
  World world = createWorld();
  std::vector<std::string> problems;
  bool ok = world.human->setConfig({{"touchCurveRadius", -0.1}}, &problems);
  LOCO_CHECK(!ok);
  bool mentions = false;
  for (const std::string& p : problems) {
    if (p.find("touchCurveRadius") != std::string::npos) mentions = true;
  }
  LOCO_CHECK(mentions);
}

LOCO_TEST(ts_touch_manual) {
  World world = touchWorld({{"variation", 0.0}});
  ProceduralHuman& human = *world.human;
  CompositeSurfaceDetector detector;
  Vec3 wall = addSurface(world, detector, SurfaceKind::kWall, Side::kRight, 0.55, 0);
  (void)wall;
  human.setAutoTouch(false);
  simulate(world, 0.5);
  Vec3 forward = human.locomotion.body.state.forward;
  Vec3 out = forward;
  out.cross(UP);
  // The wall face toward the character, at chest height and a little
  // ahead.
  Vec3 point = human.position() + out * 0.45 + forward * 0.15;
  point.y = 1.25;
  Vec3 faraway = point + out * 1;
  LOCO_CHECK(human.touch(faraway) == false);
  LOCO_CHECK(human.touch(point) == true);
  simulate(world, 2, {}, withStart(0.5));
  LOCO_CHECK(human.touchPhase(Side::kRight) == TouchPhase::kNone);

  int touched = 0;
  human.onTouch([&](const TouchEvent&) { ++touched; });
  TouchOptions hold;
  hold.hold = true;
  LOCO_CHECK(human.touch(point, hold) == true);
  simulate(world, 2, {}, withStart(2.5));
  LOCO_CHECK(human.touchPhase(Side::kRight) == TouchPhase::kContact);
  LOCO_CHECK(touched == 1);
  // The normal is looked up on the wall: the palm faces it. (The
  // wall's face toward the character is -X.)
  PalmGeometry geom = palmGeometry(human, Side::kRight);
  LOCO_CHECK(std::abs(palmNormal(human, Side::kRight, geom).dot(Vec3(-1, 0, 0))) > 0.85);
  human.releaseTouch();
  simulate(world, 1, {}, withStart(4.5));
  LOCO_CHECK(human.touchPhase(Side::kRight) == TouchPhase::kNone);
}
