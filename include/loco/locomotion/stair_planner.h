// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/StairPlanner.ts.
#pragma once

#include <array>
#include <limits>
#include <vector>

#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "loco/rig/measure_feet.h"
#include "loco/terrain/foot_placement.h"
#include "loco/terrain/ground_detector.h"
#include "loco/terrain/ground_profile.h"
#include "loco/terrain/narrow_path.h"

namespace loco {

// A dip no wider than `maxGapStep` and deeper than this below the ground on
// both sides (x stepLength; a crevice between two rocks, a trench) it also
// crosses with a long step, though it could step down into it: it stepped
// into it, with the body going down too.
inline constexpr double GAP_DIP = 0.1;

// Result of gapJump / gapAhead: the distance to the edge of a gap it jumps
// across and its width, along the direction of travel, and the height of the
// other side.
struct GapJumpOut {
  double edge = 0;
  double width = 0;
  double far = 0;
};

// Stairs and steps, detected from the geometry (nothing has to be marked):
//  - when a step would land on a change of level (an edge under the foot or
//    between the feet), it samples the profile of the ground along the
//    direction of travel (GroundProfile) and moves the landing so that the
//    whole foot rests on one tread, without skipping any tread it can step on
//    (the gaps between the treads of stairs without risers are stepped over);
//  - while there are edges ahead, the root follows a smooth line over the
//    treads (`groundHeight`) instead of the ground right under it, and the
//    speed is limited so that each step climbs one tread;
//  - a riser higher than `maxStepUp` is a wall, and a drop deeper than
//    `maxStepDown` an edge it doesn't step down from: the feet stop before it
//    and so does the body. It looks far enough ahead to brake in time and
//    remembers the edge (a point and which way it runs) while it is nearby,
//    so that it also brakes before it when it sets off towards it in another
//    direction.
// On curved and spiral stairs, while the body turns, the ground is sampled
// along the arc each foot follows.
// On ground without edges it does nothing (and doesn't sample).
class StairPlanner {
 public:
  StairPlanner(GroundDetector& detector, const LocomotionConfig& config, double footLength,
               const FootExtent* extent = nullptr);

  GroundProfile profile;
  // The last profile had edges: there are stairs or steps under or ahead of
  // the character.
  bool active = false;
  // How much the root follows the line over the treads (0-1).
  double blend = 0;
  // The ground under the body is level whatever the profile says: the root
  // leaves the line over the treads (`blend` goes to 0). Balancing on a low
  // narrow path, turned on it, the profile across it saw its sides as steps
  // and the root went down the line between the path and the ground beside
  // it (with the knees bent, 20 cm lower).
  bool level = false;
  // Depth of the treads of the stairs (m; 0 = no flight of stairs, a single
  // step or none).
  double run = 0;
  // Point (world) on the edge of the last riser it can't climb or drop it
  // can't step down that it found or looked at; NaN if none. It remembers up
  // to `kMaxWalls` of them while they are nearby (two at a corner).
  Vec3 wall{std::numeric_limits<double>::quiet_NaN(), 0, 0};
  // Horizontal unit normal of that edge, towards the wall (or the drop).
  Vec3 wallNormal;
  // How far that edge goes on each side of `wall` (m, along (n.z, -n.x) with
  // n = `wallNormal`; `wallFrom` <= 0 <= `wallTo`): up to `WALL_EXTENT` x
  // stepLength, or less where it ends before.
  double wallFrom = 0;
  double wallTo = 0;
  // Height of the ground on the other side of that edge (m; -Infinity if
  // there is none): it is a wall only from ground from which that change of
  // level can't be stepped (going down stairs, the side of a lower tread may
  // be a drop it can step down).
  double wallBeyond = -std::numeric_limits<double>::infinity();
  // Width of the gap behind that edge, along its normal, up to ground it can
  // step on again (m; Infinity if there is none within `maxGapStep`): coming
  // at it within that distance, it crosses it with a long step (see
  // `gapAcross`).
  double wallGap = std::numeric_limits<double>::infinity();
  // Height of the ground on the other side of that gap (m; NaN if there is
  // no gap within reach).
  double wallFar = std::numeric_limits<double>::quiet_NaN();
  // `wallGap` and `wallFar` for a jump: up to ground JUMP_DROP times a step
  // down lower (see `gapAhead`).
  double wallJump = std::numeric_limits<double>::infinity();
  double wallJumpFar = std::numeric_limits<double>::quiet_NaN();
  // The last step stopped just before a gap it crosses, because the other
  // side was out of reach: until the step that crosses it, it slows down
  // (see LocomotionController), or the body went on and the next step was
  // very long.
  bool gapWait = false;
  // The last step stopped before a gap it would step across (no wider than
  // `maxGapStep`) because from there the other side was out of reach (by a
  // few centimetres, at an angle or with the stance foot back from the edge):
  // the edge guard doesn't let the body go on over it as over one it steps
  // across, and the jumps take it (see aheadOfWall, gapAhead). Before, both
  // feet stopped at the edge and the body went on over the crevice and sank,
  // with the legs split. Until a step crosses it, a jump lands or it is
  // reset.
  bool crossHeld = false;
  // The last step crosses a gap (from the stance foot to the landing), or
  // stops just before one to cross it with the next: meanwhile it doesn't
  // speed up (see LocomotionController). Speeding up after a turn, the
  // landing went further and further: a 1.1 m step.
  bool gapCrossing = false;
  // It is going to jump across the gap ahead running, without stopping (set
  // by LocomotionController, see `gapAhead`): the edge guard doesn't brake
  // for gaps it jumps across.
  bool leaping = false;
  // How much longer than the step it would take it can make the one that
  // crosses a gap (1 walking; see GAP_STRETCH).
  double gapStretch = 1;

  // Jump in height that counts as an edge (m).
  double edgeHeight() const;
  // The heel extends this far behind the ankle (m): measured on the mesh or,
  // without it, HEEL_BACK.
  double heelBack() const;
  // The toes extend this far ahead of the ankle (m): measured on the mesh
  // or, without it, TOE_TIP.
  double toeFront() const;
  // Longest step across a gap (m, ankle to ankle along the way it goes):
  // over the widest one (`maxGapStep`), from the stance foot just before its
  // edge to the landing just past the other one (see GAP_STEP_SLACK).
  double gapReach() const;

  // How it goes: how much it runs (0-1; running fully, the step that crosses
  // a gap can be up to GAP_STRETCH times the one it would take) and its
  // speed (m/s).
  void setMotion(double runIn, double speed);

  // Speed to which it slows down while `gapWait` (m/s).
  double gapWaitSpeed() const;

  // Widest gap it jumps across (m): `maxGapJump`, up to `maxGapJumpRun`
  // running (in proportion to the speed, from walkSpeed to jogSpeed), and
  // what the edges are located to (GAP_TOLERANCE); 0 if none.
  double jumpWidth() const;

  // Stopped at `position` (world) on ground at `ground`, wanting to go in
  // the horizontal unit direction `direction`: if just ahead there is the
  // edge of a gap it jumps across (wider than `maxGapStep` and up to
  // `maxGapJump` that way, see JUMP_MIN_COS), it fills `out` (the distance
  // to its edge and its width, along `direction`, and the height of the other
  // side) and returns true. Among the walls it remembers: no raycasts.
  bool gapJump(const Vec3& position, const Vec3& direction, double ground, GapJumpOut& out);

  // `gapJump` for the edge of a gap up to `within` m ahead (along
  // `direction`).
  bool gapAhead(const Vec3& position, const Vec3& direction, double ground, double within,
                GapJumpOut& out, bool square = false);

  // Forgets the stairs (after a reset or a teleport).
  void reset();

  void update(double dt);

  // Moves the stored world positions (see `LocomotionController.shift`).
  void shift(const Vec3& offset);

  // Distance from `position` (world), going in the direction `forward`, to
  // the edge of the riser it can't climb (or the drop it can't step down),
  // if it is going towards it and would cross it near the point it found;
  // Infinity otherwise. With `clearance`, to where it would be that far from
  // the edge (measured perpendicular to it: coming at it at an angle, it
  // stops just as far from it; it can be negative). The nearest of the walls
  // it remembers that are walls from ground at `ground` (by default,
  // `position.y`).
  double wallAhead(const Vec3& position, const Vec3& forward, double clearance = 0,
                   double ground = std::numeric_limits<double>::quiet_NaN());

  // Mean slope of the ground ahead (rise / run, + uphill) along `forward`
  // from `position` (world), from the last look ahead (see aheadSlope); 0 if
  // it was looking another way or is already past where it looked.
  double slopeAhead(const Vec3& position, const Vec3& forward);

  // Distance from `position` (world), going in the direction `forward`, to
  // where it is `clearance` from the foot (or top) of a slope steeper than
  // `maxSlope` it saw ahead (see lookFarAhead), if it is going towards it
  // and would get there within WALL_EXTENT x stepLength of the point found;
  // Infinity otherwise. Past it, it forgets it.
  double steepAhead(const Vec3& position, const Vec3& forward, double clearance = 0);

  // The body stopped at `position` (world), on ground at `ground`, going in
  // the direction `direction` (horizontal, unit), because just ahead there is
  // a change of level it can't step: it finds the edge and remembers it as a
  // wall (if it doesn't know it yet).
  void noteLedge(const Vec3& position, const Vec3& direction, double ground);

  // The root moves from (`fromX`, `fromZ`), on ground at `ground`, to (`toX`,
  // `toZ`), over a change of level it can't step (see BodyController.gapLine):
  // if it is a gap it steps across (`maxGapStep`), the height to follow over
  // it (that of the side it comes from); NaN if not. A step can cross a gap
  // narrower than itself without the profile seeing it: the first time, it
  // finds the edge and remembers it (a few raycasts); then, none.
  double gapLine(double fromX, double fromZ, double toX, double toZ, double ground);

  // How far `position` (world) is closer than `clearance` to the walls it
  // remembers, on this side of them and along them: returns that distance
  // (m; 0 if none) and in `out` the horizontal shift that takes it back to
  // `clearance` from each (those that are walls from ground at `ground`).
  double wallPush(const Vec3& position, double clearance, Vec3& out,
                  double ground = std::numeric_limits<double>::quiet_NaN());

  // Height the root follows at `position` (world), given the ground right
  // under it (NaN if there is none): over stairs, the line over the treads
  // (blended in and out with `blend`; all of it if there is no ground);
  // elsewhere, that ground.
  double groundHeight(const Vec3& position, double ground);

  // Slope of the line over the treads at `position` in the direction
  // `forward` (rise / run; + uphill), weighted with `blend`; 0 if it isn't
  // following one.
  double slope(const Vec3& position, const Vec3& forward);

  // Landing of a step over stairs. `start`: ankle of the foot that takes
  // off; `stance`: ankle of the planted one and the ground under it;
  // `landing`: where it would land on its own (flat ankle, already on the
  // ground) with `ground`, the query of the ground its foot placement made
  // there; `direction`: horizontal direction of travel; `center`: center of
  // the turn of the body, if it is turning (curved or spiral stairs: the
  // ground is sampled along the arc the foot follows). `probe`: if it doesn't
  // know yet whether there are stairs, it may look for steps higher than the
  // foot placement sees (one raycast; see `levelChange`). `reach`: how far
  // ahead of the stance foot it must see a riser it can't climb or a drop it
  // can't step down, to brake in time before it (m; see `lookFarAhead`);
  // `stride`: about what it advances until the next step (m); `sampleReach`:
  // how far ahead of the stance foot the profile of stairs goes at least (m;
  // `reach` by default; less while it speeds up, see LocomotionController).
  // Near a wall it knows, the landing also keeps off it (`keepOffWall`).
  // Returns the new desired ankle position in `out` (on the chosen tread)
  // and true, or false if it doesn't change (no edges, or the landing is
  // already good).
  bool planLanding(const Vec3& start, const Vec3& stance, double stanceGround, const Vec3& landing,
                   const FootGroundState& ground, double ankleHeight, const Vec3& direction,
                   const Vec3* center, Vec3& out, bool probe = true, double reach = 0,
                   double stride = 0,
                   double sampleReach = std::numeric_limits<double>::quiet_NaN());

  // The step (from `start`, the ankle of the foot that takes off) lands in a
  // dip it crosses (see GAP_DIP) that the profile doesn't see: a crevice
  // between two rocks whose near side slopes down into it (the profile sees
  // treads between edges, and a face sloping down is not an edge). The
  // landing (`landing`, world ankle, already placed) more than GAP_DIP below
  // the stance foot (on ground at `stanceGround`); along `direction`,
  // through the landing, its sides: ahead, the nearest ground more than
  // GAP_DIP above it and no more than DIP_RIM x GAP_DIP below the stance
  // foot, within a step of it; behind, the nearest ground more than GAP_DIP
  // above it that can be stood on (not steeper than `maxSlope`), or the
  // stance foot if there is none on that line, where the foot took off.
  // Between them, no wider than `maxGapStep`, with room for the whole foot
  // past it, the dip. Like a gap it crosses: the foot just before it or past
  // it, whichever is closer in proportion to the step (past it, no farther
  // than the longest step across a gap). Returns that landing in `out`
  // (height: that of the stance foot; it is placed again) and true, or false.
  bool crossDip(const Vec3& start, const Vec3& stance, double stanceGround, const Vec3& landing,
                double ankleHeight, const Vec3& direction, Vec3& out);

  // Chooses where the foot rests when the planned landing (`landing`, world
  // ankle, already placed; `ground`, the query of the ground its foot
  // placement made there) is on ground steeper than `maxSlope`: the face of
  // a crevice between two rounded rocks, the side of a stone. Nobody puts a
  // foot there: around it, the nearest spot where the whole foot rests on
  // firm ground (under the heel, the ankle and the tips of the toes: not
  // steeper than `maxSlope`, within a step up or down of the stance foot, on
  // ground at `stanceGround`), along `direction` (shorter or longer, not
  // behind where the foot took off, `start`, nor farther from the stance foot
  // than the longest step across a gap) or a little to a side (see
  // FIRM_SIDE), not on the stance foot (see FIRM_APART). Returns it in `out`
  // (height: that of the stance foot; it is placed again) and true, or false
  // (the landing is firm, or there is none within reach: it stays). Also on
  // the bottom of a crevice deeper than a step down: then all around, within
  // reach of the stance foot. With the body still at `root`, first the spots
  // that keep it held up (ROOT_NEAR): turning in place over a crevice, each
  // foot went to the nearest firm ground, both on the same side, and the body
  // was left over the crevice.
  bool firmLanding(const Vec3& start, const Vec3& stance, double stanceGround,
                   const Vec3& landing, const FootGroundState& ground, double ankleHeight,
                   const Vec3& direction, Vec3& out, const Vec3* root = nullptr);

  // Going down from `start` to `landing` (world ankles, of the step just
  // planned): fraction of the horizontal path the foot must cover before it
  // starts to drop, so that the back of the heel has passed the edge of the
  // tread it lands on (0 if there is none).
  double dropFraction(const Vec3& start, const Vec3& landing);

  // Standing at `position` (world) on ground at `ground`, about to set off
  // in the horizontal unit direction `dir`: looks for the edge of a gap up to
  // `distance` m ahead (and remembers it, see `gapJump`). A few raycasts.
  // Setting off from right by the edge of a crevice, it saw it only with the
  // first step, already over it.
  void lookBeforeSetting(const Vec3& position, double ground, const Vec3& dir, double distance);

  // From (`x`, `z`), in the horizontal unit direction `dir`, how far (m, up
  // to `most`) there is ground it stands on from ground at `ground` (see
  // `offGround`), every half a foot: where it can land and brake after a
  // jump.
  double firmRun(double x, double z, const Vec3& dir, double ground, double most);

 private:
  // Walls it remembers at once (in a corner, two).
  static constexpr int kMaxWalls = 3;

  // A remembered wall (`wall`, `wallNormal`, `wallFrom` and `wallTo` of
  // each; point NaN if empty).
  struct WallRecord {
    Vec3 point{std::numeric_limits<double>::quiet_NaN(), 0, 0};
    Vec3 normal;
    double from = 0;
    double to = 0;
    double beyond = -std::numeric_limits<double>::infinity();
    double gap = std::numeric_limits<double>::infinity();
    double far = std::numeric_limits<double>::quiet_NaN();
    double jump = std::numeric_limits<double>::infinity();
    double jumpFar = std::numeric_limits<double>::quiet_NaN();
  };

  // A spot tried by `firmLanding`.
  struct FirmCandidate {
    double s = 0;
    double l = 0;
    double cost = 0;
  };

  // Widest gap it steps across (m): `maxGapStep`, and what the edges are
  // located to (GAP_TOLERANCE); 0 if none.
  double gapWidth() const;

  // Puts the remembered wall `k` in `wall` (and the rest of its fields);
  // false if that slot is empty.
  bool load(int k);
  // Keeps the wall in `wall` (and the rest of its fields) as the remembered
  // wall `k`.
  void store(int k);
  // (`x`, `z`), seen from the edge of `wall`, is within its extent
  // (`wallFrom`-`wallTo`).
  bool alongWall(double x, double z);
  // `wallAhead` for the wall in `wall` (and the rest of its fields).
  double aheadOfWall(const Vec3& position, const Vec3& forward, double clearance, double ground);
  // The edge of `wall` at (`x`, `z`) is a side of a narrow path:
  // `narrowWidth` before it, on this side, the ground drops too
  // (NARROW_DROP). One raycast.
  bool narrowAt(double x, double z, double ground);
  // Just beyond the edge of `wall` where (`x`, `z`) crosses it (GAP_PROBE),
  // the ground can be stepped from `ground`: the remembered edge has a gap
  // there. One raycast.
  bool gapAt(double x, double z, double ground);
  // From the edge at (`x`, `z`), coming from ground at `ground` and going in
  // the horizontal unit direction (`dx`, `dz`): how far beyond it the ground
  // it can step on starts again, if that is within `maxGapStep` and the whole
  // foot fits there (a gap it crosses with a long step); Infinity otherwise.
  // Up to `maxGapStep` / GAP_SAMPLE raycasts, and a few more if it finds it.
  double gapAcross(double x, double z, double dx, double dz, double ground,
                   double drop = std::numeric_limits<double>::quiet_NaN());
  // (`x`, `z`) is over a gap it steps across that it remembers: past its
  // edge, before the other side.
  bool overGap(double x, double z);
  // Keeps a landing (`landing`, world ankle) off the edge of the wall it
  // knows (`wall`), if the stance foot is on this side of it: the ankle at
  // least a foot and a margin from it, whichever way the foot points (in a
  // tight turn or coming at it at an angle, the profile doesn't ensure that).
  // Returns the new landing in `out` and true, or false if it doesn't
  // change. Off each of the walls it remembers (in a corner, both).
  bool keepOffWall(const Vec3& stance, const Vec3& landing, Vec3& out, double ground);
  // `keepOffWall` for the wall in `wall` (and the rest of its fields).
  bool keepOffOneWall(const Vec3& stance, const Vec3& landing, Vec3& out, double ground);
  // The step from `stance` to `landing` (world ankles; with the toes of the
  // landing) crosses the edge of a gap it steps across that it remembers
  // (see `maxGapStep`): a step that crosses it on its own, landing past it,
  // doesn't see any change of level under the feet, but the body has to
  // follow the line over it (and the landing may not be good).
  bool crossesGap(const Vec3& stance, const Vec3& landing);
  // In the profile, past `u`, a drop it can't step down that isn't a gap it
  // crosses.
  bool dropAhead(double u);
  // In the profile, past `u`, a gap it crosses.
  bool crossAhead(double u);
  // Forgets the profile (not the last wall): the body stops following the
  // line over the treads.
  void clearProfile();
  // Looks `reach` m ahead of the stance foot (one step further) for a riser
  // it can't climb or a drop it can't step down, to brake in time before it:
  // one raycast, at most every other step while it keeps going the same way.
  // If the ground there is out of reach of a step, it finds by bisection
  // where the level changes: if it is a single jump, it is a wall, and it
  // remembers it (`wall`); if not, they are stairs or a slope, which it will
  // see on reaching them.
  void lookFarAhead(const Vec3& stance, double stanceGround, const Vec3& direction, double reach,
                    double stride);
  // Looks at the ground every `maxGapStep` from `from` to `to` m ahead of
  // the stance foot, in the direction `dir` (see GAP_SCAN_SPEED): at the
  // first drop it can't step down, it finds the edge by bisection and
  // remembers it (with the gap behind it, if there is one).
  void scanForGap(const Vec3& stance, double ground, const Vec3& dir, double from, double to);
  // Remembers the wall whose edge it just found at `point`, coming in the
  // direction `direction` from ground at `ground`, and measures it; if it is
  // on an edge it already knows, it keeps that one (without measuring it
  // again). Either way, it ends up in `wall` (and the rest of its fields).
  // Instead of the farthest one, if it already remembers `kMaxWalls`.
  void foundWall(Vec3& point, const Vec3& direction, double ground);
  // Moves `point` on along `direction` (up to EDGE_REFINE foot lengths) to
  // where the ground from `ground` stops being stood on, if it is still on
  // it. The edge of a crevice between rounded rocks comes from the profile
  // at its last firm sample, up to a sample before the lip gets too steep:
  // measured from there (WALL_PROBE past it, still firm ground), the edge
  // came out short and skewed, and the jump didn't see it from the foot
  // beside it.
  void toEdge(Vec3& point, const Vec3& direction, double ground);
  // Walking along the wall it knows (the stance foot at `stance`, on ground
  // at `ground`, on this side of it), more than halfway to the end of what it
  // measured, if the edge went on: it finds it again beside the foot and
  // measures it from there. If not, past that end it wouldn't see it (it
  // would neither brake nor keep the feet off it).
  void followWall(const Vec3& stance, double ground);
  // Measures the edge of the wall just found (`wall`), coming from ground at
  // `ground` in the direction `wallNormal`. Its normal (`wallNormal`):
  // perpendicular to the edge, which it finds again a little to one side (if
  // it isn't there, to the other; if neither, it leaves that direction). How
  // far it goes on each side (`wallFrom`, `wallTo`): up to `WALL_EXTENT` x
  // stepLength, or where it ends before (a corner).
  void measureWall(double ground);
  // Normal of the edge at `wall` from what there is around it, `WALL_AROUND`
  // x foot length away: the middle of the directions in which there is a
  // change of level it can't step (half a turn on a straight edge, a quarter
  // at a corner). If it doesn't find a single such span, it leaves
  // `wallNormal` as it was.
  void normalAround(double ground);
  // Looks for the edge again on a parallel to `wallNormal` `s` m to one side
  // of `wall`, from `WALL_SEARCH` x foot length before it to as far after:
  // the first change of level from the ground of this side (`ground`), if it
  // can't be stepped. Returns the point (in a shared vector), or null.
  Vec3* edgePoint(double s, double ground);
  // There is an edge at (`x`, `z`) with normal (`nx`, `nz`), coming from
  // ground at `ground`: just in front, ground it can step on; just behind, a
  // change of level it can't.
  bool isEdge(double x, double z, double nx, double nz, double ground);
  // At (`x`, `z`) there is no ground it stands on, from ground at `ground`:
  // a change of level it can't step, no ground, or ground steeper than
  // `maxSlope` (the lip of a crevice between rounded rocks, past the edge of
  // its firm ground).
  bool offGround(double x, double z, double ground);
  // How far the edge of `wall` goes in direction `sign` along it (m),
  // knowing it is there up to `from`: it follows it in steps of `side`, up
  // to `full`, until it ends (just behind the edge, ground it can step on
  // again).
  double edgeEnd(int sign, double from, double side, double full, double ground);
  // Height of the ground just behind the edge of `wall`, coming from ground
  // at `ground` (m; -Infinity if none).
  double beyondWall(double ground);
  // Cosine of `maxSlope`: ground whose normal is less upright than this is
  // too steep to stand on (-Infinity: no limit).
  double steepCos() const;
  // Ground that rises or falls `rise` over `run` m with normals (vertical
  // component) of at least `up` is steeper than `maxSlope`: by the heights
  // and by the normals (a flight of stairs rises as much, but its treads are
  // flat).
  bool tooSteep(double rise, double run, double up) const;
  // Height of the ground at (`x`, `z`), looking for it around the height
  // `near` like the profile; -Infinity if none.
  double heightAt(double x, double z, double near);
  // Index of the tread the stance foot (at `u`, on ground at `ground`) rests
  // on; -1 if none matches.
  int stanceTread(double u, double ground);
  // A change of level of `rise` m (+ up) can be stepped: up to `maxStepUp`
  // up and `maxStepDown` down.
  bool passable(double rise) const;
  // Does the step land on a change of level? The ground under the stance
  // foot or under the toes of the landing foot is off the plane of the ground
  // under its heel (`ground`, from the foot placement). The placement looks
  // for the ground only a little above the ankle and doesn't see a higher
  // step: with `probe`, the ground under the tips of the toes is checked from
  // as high as the root looks (one raycast; a high step under the heel is
  // also under the toes).
  bool levelChange(const Vec3& stance, double stanceGround, const Vec3& landing,
                   const FootGroundState& ground, const Vec3& direction, double edge, bool probe);
  // Horizontal unit vector of a direction.
  Vec3& horizontal(const Vec3& direction) {
    return dir_.set(direction.x, 0, direction.z).normalize();
  }

  // Speed of the body (m/s): whether it can slow down before a gap (see
  // GAP_STRETCH).
  double speed_ = 0;

  const LocomotionConfig& config_;
  GroundDetector& detector_;
  // Height of the other side found by the last `gapAcross` (NaN if none).
  double gapFar_ = std::numeric_limits<double>::quiet_NaN();
  // Length of the foot, from the heel under the ankle to the toe joint (m).
  double footLength_ = 0;
  // Spots tried by `firmLanding` (reused).
  std::vector<FirmCandidate> firmCandidates_;
  GroundHit hit_ = createGroundHit();
  Vec3 tmp_;
  Vec3 dir_;
  Vec3 edge_;
  Vec3 foundAt_;
  // Foot (or top) of the last slope steeper than `maxSlope` it saw ahead
  // (see lookFarAhead; x NaN: none) and the direction it was going: it stops
  // before it (see steepAhead).
  Vec3 steepPoint_{std::numeric_limits<double>::quiet_NaN(), 0, 0};
  Vec3 steepDirection_;
  // Mean slope of the ground from the stance foot to where lookFarAhead last
  // looked (rise / run, + uphill; 0 if it was a wall, a jump or a slope
  // steeper than `maxSlope`): with it the character slows down before a
  // slope.
  double aheadSlope_ = 0;
  // The last look ahead saw the ground change level (more than a quarter of
  // a step): it looks again on the next step.
  bool relook_ = false;
  Vec3 checked_;
  // The walls it remembers (`wall`, `wallNormal`, `wallFrom` and `wallTo` of
  // each; point NaN if empty).
  std::array<WallRecord, kMaxWalls> walls_;
  // Last point far ahead where it looked for a wall (world; NaN if none) and
  // the direction it was going.
  Vec3 lookedAt_{std::numeric_limits<double>::quiet_NaN(), 0, 0};
  // Up to where it looked for gaps along the way it goes (world; NaN if it
  // didn't, see GAP_SCAN_SPEED).
  Vec3 scannedAt_{std::numeric_limits<double>::quiet_NaN(), 0, 0};
  Vec3 lookedDirection_;

  // The foot measured on the model's mesh, if it could be (see measureFeet).
  const FootExtent* extent_ = nullptr;
};

}  // namespace loco
