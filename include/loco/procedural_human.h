// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/ProceduralHuman.ts.
//
// Human character with procedural locomotion (no baked animations).
//
// Control:
//  - continuous: `targetSpeed` (m/s), `targetHeading` (rad, positive = to
//    the left), `targetCrouch` (0–1);
//  - actions: `moveTo()`, `stop()`, `jump()`, `touch()` (and, with
//    `touchables`, it touches things on its own when passing by).
// Setting the speed or heading by hand cancels the current `moveTo`.
#pragma once

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "loco/body/touch_controller.h"
#include "loco/config.h"
#include "loco/locomotion/foot_target.h"
#include "loco/locomotion/gait_controller.h"
#include "loco/locomotion/jump_controller.h"
#include "loco/locomotion/jump_profile.h"
#include "loco/locomotion/locomotion_controller.h"
#include "loco/math.h"
#include "loco/navigation/move_to_controller.h"
#include "loco/navigation/path_planner.h"
#include "loco/rig/human_rig.h"
#include "loco/terrain/colliders.h"
#include "loco/terrain/foot_placement.h"
#include "loco/terrain/ground_detector.h"
#include "loco/terrain/surface_detector.h"

namespace loco {

// Events of the character and the data they receive.
struct FootstepEvent {
  // A foot touches the ground (at the end of a step or when landing from a
  // jump).
  Side side = Side::kRight;
  Vec3 position;
  double speed = 0;
};
struct LiftoffEvent {
  // Leaves the ground in a jump.
  double speed = 0;
};
struct LandEvent {
  // Touches the ground after a jump; `impactSpeed` = falling speed (m/s).
  double impactSpeed = 0;
};
struct ArriveEvent {
  // Reached the `moveTo` destination (not emitted if it is cancelled).
  Vec3 position;
};
struct TouchEvent {
  // A hand rests on a surface (`point`, world).
  Side side = Side::kRight;
  Vec3 point;
};

// Options for `moveTo`.
struct MoveToOptions {
  bool run = false;
  bool avoid = true;
};

// Options for `followPath`.
struct FollowPathOptions {
  bool run = false;
};

// Options for creating a procedural character (see `createProceduralHuman`).
// The model (and the ground/surface detectors, and the collider list) must
// outlive the character: it keeps pointers into them, it doesn't own them.
struct ProceduralHumanOptions {
  // Root of the character (e.g. the loaded scene). The library moves and
  // orients it: don't move it yourself while the character is active.
  Node* model = nullptr;
  // Names of the model's bones (see `mixamoMapping` for an example).
  HumanRigMapping mapping;
  // Ground it walks on: your own detector implementing `GroundDetector`
  // (heightmap, physics…). (TS also accepts the meshes to raycast against;
  // there are no meshes in this port.)
  GroundDetector* ground = nullptr;
  // What it can touch with its hand when passing by (columns, walls,
  // railings): your own detector (`SurfaceDetector`). Without it, it only
  // touches with `touch()`. (TS also accepts meshes; there are none here.)
  SurfaceDetector* touchables = nullptr;
  // What isn't ground and it mustn't go through (tree trunks, columns,
  // walls, railings, furniture): vertical cylinders `{ center, radius,
  // height? }` or boxes. `moveTo` goes round them; with your own controls,
  // it slides along them (head-on, it stops in front). They can be the same
  // meshes as `touchables`. (TS takes THREE meshes for boxes; here boxes are
  // analytic, see `Collider`.)
  const std::vector<Collider>* colliders = nullptr;
  // Direction (world, horizontal) the model faces at rest. Estimated from
  // the rig by default.
  std::optional<Vec3> forward;
  // Predefined walking style (see `stylePresets()`): 'tired', 'sneaky',
  // 'athletic' or 'heavy'. Applied on top of the defaults; `config` is
  // applied afterwards and takes precedence over it. Empty = no style.
  std::string preset;
  // Parameters to change; the rest take their default value (or the
  // `preset`'s). Lengths are given for the reference character (1.83 m) and
  // scaled with `bodyScale`.
  ConfigPatch config;
  // Factor the lengths in the configuration are multiplied by (step,
  // heights, crouch…). nullopt (the default, 'auto'): the model's leg length
  // / the reference character's, so that a shorter or taller character keeps
  // its proportions. 1 = use the lengths as they are, in meters.
  std::optional<double> bodyScale;
  // Speeds and rates according to size (dynamic similarity, as between a
  // child and an adult). 'auto' (the default): speeds × √bodyScale; rates
  // (steps per second, turns, springs) ÷ √bodyScale; durations × √bodyScale;
  // accelerations and gravity, unchanged. 'off': speeds and rates from the
  // configuration, whatever the size (only lengths are scaled).
  // `targetSpeed`, `speed`, `velocity` and events are always in real m/s.
  std::string speedScale = "auto";
  // Maximum simulation step (s). If a frame lasts longer (e.g. 1/20 s), it
  // is simulated in several steps so that the result doesn't depend on the
  // frame rate. 1/30 by default.
  double maxTimeStep = 1.0 / 30.0;
  // Maximum time simulated per call to `update` (s): after a long stall it
  // doesn't "catch up" on all of it. 0.25 by default.
  double maxFrameTime = 0.25;
  // Seed for the natural variation (integer). Characters with different
  // seeds don't move the same way; the same seed repeats exactly the same
  // motion. 1 by default.
  int seed = 1;
};

class ProceduralHuman {
 public:
  // Creates a procedural character. Returns nullptr and fills `problems`
  // (when given) if the mapping or the configuration is invalid (TS throws
  // `RigMappingError` or `ConfigError` instead).
  static std::unique_ptr<ProceduralHuman> create(const ProceduralHumanOptions& options,
                                                 std::vector<std::string>* problems = nullptr);

 private:
  // Everything the constructor needs, validated up front by `prepare` (the
  // constructor itself can't fail: this port never throws).
  struct Prepared {
    HumanRig rig;
    std::vector<std::string> warnings;
    ProceduralHumanConfig mutableConfig;
    ProceduralHumanConfig scaledConfig;
    double bodyScale = 1;
    double speedScale = 1;
    double legLength = 0;
    double clock = 1;
    bool geometric = true;
    double maxTimeStep = 1.0 / 30.0;
    double maxFrameTime = 0.25;
    GroundDetector* detector = nullptr;
    Vec3 forward;
    int seed = 1;
    SurfaceDetector* touchables = nullptr;
    const std::vector<Collider>* colliders = nullptr;
  };

  explicit ProceduralHuman(Prepared&& prepared);

  static std::optional<Prepared> prepare(const ProceduralHumanOptions& options,
                                         std::vector<std::string>& problems);

  // The configuration as edited by `setConfig` (unscaled); `config` refers
  // to it, `effectiveConfig` to `scaledConfig_`. Declared first: the
  // references below are bound to them, and members initialize in
  // declaration order.
  ProceduralHumanConfig mutableConfig_;
  ProceduralHumanConfig scaledConfig_;

 public:
  // ---------- Public fields (TS `readonly`) ----------

  // Active configuration, with the lengths of the reference character
  // (unscaled). To change it at runtime use `setConfig` (it validates the
  // values).
  const ProceduralHumanConfig& config;
  // Configuration used for the simulation: `config` with lengths ×
  // `bodyScale`. With `speedScale: 'auto'`, speeds and accelerations are
  // also × `bodyScale` (leans per acceleration ÷), on the simulation's
  // internal clock (see `speedScale`).
  const ProceduralHumanConfig& effectiveConfig;
  // Factor applied to the lengths in the configuration.
  const double bodyScale;
  // Factor applied to speeds: √bodyScale with `speedScale: 'auto'`;
  // otherwise 1.
  const double speedScale;
  // Average leg length of the model (m).
  const double legLength;
  // Bones of the model found with the mapping.
  HumanRig rig;
  // Non-blocking warnings: about the mapping (missing optional bones…) and
  // the model (rest pose, scale, origin, proportions outside what is
  // tested; see `checkModel`). Show them during development. (`setConfig`
  // also appends here when a construction-only parameter is ignored.)
  std::vector<std::string> warnings;
  // Advanced access to the locomotion controller (internal state of the
  // gait, feet, pelvis…).
  LocomotionController locomotion;
  // Advanced access to the point and click.
  MoveToController navigation;

  // ---------- Control ----------

  // Desired speed (m/s). Setting it cancels the current `moveTo`.
  double targetSpeed() const;
  void setTargetSpeed(double value);

  // Desired heading (rad; 0 = initial orientation, positive = to the left).
  // Setting it cancels the `moveTo`.
  double targetHeading() const;
  void setTargetHeading(double value);

  // Desired crouch (0 = standing, 1 = fully crouched).
  double targetCrouch() const;
  void setTargetCrouch(double value);

  // Walk (or jog, with `run`, at `jogSpeed`) to a point on the ground
  // (world). If something it can't step is in the way (a riser higher than
  // `maxStepUp`, a drop deeper than `maxStepDown`, a hole), it plans a route
  // round it from the start and follows it with curves; it goes up a
  // platform by its stairs. If the point can't be reached, it goes to the
  // reachable one closest to it (`moveTarget`). With `avoid: false`, in a
  // straight line (it stops in front of what it can't step). It only sees
  // the ground: not walls or columns that aren't part of it. In the air
  // (jumping), it plans the route on landing.
  void moveTo(const Vec3& point, const MoveToOptions& options = {});

  // Walk (or jog, with `run`, at `jogSpeed`) along a route (world points;
  // the last one is the destination), e.g. from a navmesh: it heads for a
  // point a little ahead on it, so it turns at its corners along curves. It
  // doesn't check it: what it can't step, it stops in front of.
  void followPath(const std::vector<Vec3>& points, const FollowPathOptions& options = {});

  // Stop: cancels the `moveTo` and sets the desired speed to 0.
  void stop();

  // What it mustn't go through, besides the ground (see the `colliders`
  // option); null = nothing.
  const std::vector<Collider>* colliders() const;
  void setColliders(const std::vector<Collider>* value);

  // What it can touch when passing by: null = nothing (only `touch()`). Can
  // be changed at any time (e.g. when loading another area).
  SurfaceDetector* touchables() const;
  void setTouchables(SurfaceDetector* value);

  // Touch on its own whatever is within reach when passing by (with
  // `touchables`). Yes by default.
  bool autoTouch() const;
  void setAutoTouch(bool value);

  // While walking, slide the hand along what it touches while it stays
  // alongside (a wall, a railing; a column, until it is behind). Yes by
  // default; with false, it touches and lets go.
  bool touchSlide() const;
  void setTouchSlide(bool value);

  // Rest a hand on `point` (world): it brings the hand there, palm towards
  // the surface; while walking, it slides it along the surface (`slide`,
  // `touchSlide` by default) and withdraws it as when passing by (or, with
  // `hold`, when `releaseTouch` is called). Returns false if it can't reach
  // (taking into account where it is walking), if it is running or in the
  // air.
  bool touch(const Vec3& point, const TouchOptions& options = {});

  // Withdraws the hand (or both) from the surface.
  void releaseTouch(std::optional<Side> side = std::nullopt);

  // What a hand is doing: 'none', 'reach' (moving towards the surface),
  // 'contact' (resting) or 'release' (coming back).
  TouchPhase touchPhase(Side side) const;

  // Jump. Without `intent`, `jumpSpeed` up, keeping its speed; with
  // `{ distance }` and/or `{ height }` (m), as far (from standing, a long
  // jump) or as high as that, up to what it can (see `computeJumpProfile`).
  // The crouch, the arms, the trunk and the timings follow from it. Returns
  // false if it isn't possible right now (already in the air or preparing a
  // jump).
  bool jump(const std::optional<JumpIntent>& intent = std::nullopt);

  // Advances the simulation by `dt` seconds. Call once per frame, after
  // giving commands and before rendering.
  void update(double dt);

  // ---------- State ----------

  // Position of the character's root (world). Don't modify it: use `reset`
  // after moving it.
  const Vec3& position() const;

  // Current horizontal speed (m/s).
  double speed() const;

  // Current velocity (world, m/s).
  Vec3 velocity() const;

  // Current heading (rad).
  double heading() const;

  // In the air (jumping)?
  bool airborne() const;

  // Jump phase: GROUNDED, TAKEOFF, AIRBORNE or LANDING.
  JumpPhase jumpPhase() const;

  // Current crouch (0–1).
  double crouch() const;

  // How much it is balancing on a narrow path (0–1; see `narrowWidth`):
  // feet in line, arms out, slower. It detects the path on its own.
  double balance() const;

  // How much it is going along a ledge with its back to the wall (0–1; see
  // `ledgeWidth`): it goes sideways, facing away from the wall, bringing one
  // foot up to the other. It detects the ledge on its own. Along it,
  // `heading` is where it goes; the body faces `facingOffset` rad from there
  // (see `locomotion.body.state`).
  double ledge() const;

  // idle (still, feet on the ground) or walk (taking steps, walking or
  // running).
  GaitMode gaitMode() const;

  // How much it runs instead of walking (0 = walking, 1 = running).
  double runBlend() const;

  // Pace of the run (0–1): 0 = jogging (up to `jogSpeed`), 1 = a full run
  // (at `runSpeed`).
  double runPace() const;

  // Destination of the current `moveTo` (or `followPath`), or null.
  const Vec3* moveTarget() const;

  // What is left of the route of the current `moveTo` or `followPath`
  // (world points, a copy; the last one is `moveTarget`), or nullopt if it
  // goes in a straight line or isn't going anywhere.
  std::optional<std::vector<Vec3>> movePath() const;

  // What the foot placement found under a foot (raycasts of the heel and the
  // toes, hit point and normal, ankle target). It is updated in each
  // `update`.
  const FootGroundState& footGround(Side side) const;

  // State of a foot: PLANT, PLANTED, LIFT or SWING.
  FootPhase footPhase(Side side) const;

  // ---------- Configuration ----------

  // Changes parameters at runtime (they are validated; if any is invalid,
  // none is applied). Returns false and fills `problems` when invalid. See
  // `kConstructionOnlyParams` for those that only count when creating the
  // character (they are reported in `warnings` instead).
  bool setConfig(const ConfigPatch& changes, std::vector<std::string>* problems = nullptr);

  // Switches to a walking style at runtime: the whole configuration goes
  // back to the defaults + the style (`'default'` = no style) + `overrides`.
  // Anything changed earlier with `setConfig` is lost (pass it in
  // `overrides` to keep it). Returns false and fills `problems` on an
  // unknown preset or invalid overrides.
  bool applyPreset(const std::string& preset, const ConfigPatch& overrides = {},
                   std::vector<std::string>* problems = nullptr);

  // ---------- Events ----------

  // Subscribes to an event. Returns a function that cancels the
  // subscription. (TS has one `on(event, listener)` / `off(event, listener)`;
  // a `std::function` has no identity to remove by, so each event has its
  // own typed subscription here.)
  std::function<void()> onFootstep(std::function<void(const FootstepEvent&)> listener);
  std::function<void()> onLiftoff(std::function<void(const LiftoffEvent&)> listener);
  std::function<void()> onLand(std::function<void(const LandEvent&)> listener);
  std::function<void()> onArrive(std::function<void(const ArriveEvent&)> listener);
  std::function<void()> onTouch(std::function<void(const TouchEvent&)> listener);

  // ---------- Lifecycle ----------

  // Still (desired speed 0, no moveTo), with the feet on the ground under
  // the character at its current position and with the initial orientation.
  // Use it after moving the model by hand (teleporting); the ground is
  // searched up to 50 m below.
  void reset();

  // Moves the character by `offset` (world) without changing its motion: it
  // keeps walking, running or flying through the air exactly the same, with
  // the feet, the trajectories and the `moveTo` destination shifted along
  // with it (unlike moving the model and calling `reset`, which stops it).
  void shiftOrigin(const Vec3& offset);

  // Stops controlling the skeleton and returns it to its rest pose (e.g. to
  // hand the model over to another system). To control it again: `reset()`.
  void restPose();

  // Returns the model to its rest pose and removes the subscriptions.
  void dispose();

 private:
  // Straddling a gap (the ground under the root lower than the feet stand,
  // by more than `maxStepDown`), a route starts from the foot on the ground
  // closest to `target` (moves `start` there).
  void startOnFeet(Vec3& start, const Vec3& target);

  // Following the route of a `moveTo`, stuck (it wants to walk but doesn't
  // move for STUCK_TIME, e.g. in front of something the route cut too
  // close): it plans it again from where it is, at most MAX_REPLANS times.
  void replanIfStuck(double dt);

  void emitEvents(bool wasNavigating);
  void emitFootstep(const FootstepEvent& event);
  void emitLiftoff(const LiftoffEvent& event);
  void emitLand(const LandEvent& event);
  void emitArrive(const ArriveEvent& event);
  void emitTouch(const TouchEvent& event);

  PathPlanner pathPlanner_;
  std::optional<std::vector<Collider>> colliderList_;
  std::unique_ptr<Colliders> collidersObj_;
  std::vector<Vec3> route_;
  // For each point of `route_`, whether the stretch that ends at it goes
  // along a narrow path.
  std::vector<bool> routeNarrow_;
  Vec3 routeStart_;
  // Destination of the last `moveTo` with a route (to plan it again if it
  // gets stuck), and how.
  Vec3 routeTarget_;
  bool routeRun_ = false;
  // Seconds stuck on that route, and how many times it has planned it again.
  double stuckTime_ = 0;
  int replans_ = 0;
  // A `moveTo` given in the air: it plans its route on landing.
  bool planOnLanding_ = false;
  double maxTimeStep_;
  double maxFrameTime_;
  // Simulation seconds per real second. With `speedScale: 'auto'`, the
  // configuration is scaled as a geometric copy of the character (lengths,
  // speeds and accelerations × bodyScale), and the clock runs at
  // 1/√bodyScale: the result is dynamic similarity (speeds × √s, times × √s,
  // accelerations unchanged), also for the internal constants of the
  // locomotion. Speeds are converted on the way in and out (× clock = real
  // m/s).
  double clock_;
  // Is the configuration scaled as a geometric copy (`speedScale: 'auto'`)?
  bool geometric_;

  template <typename Event>
  struct ListenerSlot {
    int id = 0;
    std::function<void(const Event&)> fn;
  };
  std::vector<ListenerSlot<FootstepEvent>> footstepListeners_;
  std::vector<ListenerSlot<LiftoffEvent>> liftoffListeners_;
  std::vector<ListenerSlot<LandEvent>> landListeners_;
  std::vector<ListenerSlot<ArriveEvent>> arriveListeners_;
  std::vector<ListenerSlot<TouchEvent>> touchListeners_;
  int nextListenerId_ = 1;
  std::array<FootPhase, 2> previousPhase_{{FootPhase::kPlanted, FootPhase::kPlanted}};
  JumpPhase previousJump_ = JumpPhase::kGrounded;
};

// Creates a procedural character. Returns nullptr and fills `problems`
// (when given) if the mapping or the configuration is invalid.
std::unique_ptr<ProceduralHuman> createProceduralHuman(const ProceduralHumanOptions& options,
                                                       std::vector<std::string>* problems = nullptr);

}  // namespace loco
