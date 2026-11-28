// Port of the one test of tests/jumpProfile.test.ts that has no counterpart
// in tests/test_jump_profile.cpp: "el tuck, la preparación del aterrizaje y
// los brazos en el aire van con el vuelo; la amortiguación, con el impacto".
//
// The other seven TS tests are already covered by test_jump_profile.cpp
// (jump_reference_standing, jump_reference_stride, jump_long_standing_ts,
// jump_high_standing_ts, jump_moving_ts, jump_unreachable_ts,
// jump_ballistic, jump_moving_lower, jump_higher_more_effort,
// jump_landing_time_for). See docs/deviations_tests.md.
#include <cmath>
#include <vector>

#include "loco/config.h"
#include "loco/locomotion/jump_profile.h"
#include "test_harness.h"

using namespace loco;

namespace {

JumpProfile profile(double speed, JumpIntent intent = JumpIntent{}, std::optional<double> rise = std::nullopt) {
  JumpProfileInput in;
  in.speed = speed;
  in.intent = intent;
  in.rise = rise;
  return computeJumpProfile(defaultConfig(), in);
}

JumpProfile profileHeight(double speed, double height) {
  JumpIntent intent;
  intent.height = height;
  return profile(speed, intent);
}

bool increasing(const std::vector<double>& values) {
  for (std::size_t i = 1; i < values.size(); i++) {
    if (!(values[i] > values[i - 1])) return false;
  }
  return true;
}

}  // namespace

LOCO_TEST(ts_jumpprofile_tuck_and_arms_follow_flight) {
  const ProceduralHumanConfig& c = defaultConfig();
  std::vector<JumpProfile> ps = {profileHeight(0, 0.1), profileHeight(0, 0.3), profileHeight(0, 0.6)};
  LOCO_CHECK(increasing({ps[0].flight, ps[1].flight, ps[2].flight}));
  // Fixed fractions of the flight: they stay stretched for an instant, tuck
  // until near the top and from there head to the landing, with no pause
  // between the two.
  const double tuckDelayShare = ps[0].tuckDelay / ps[0].flight;
  const double tuckTimeShare = ps[0].tuckTime / ps[0].flight;
  const double landingPrepShare = ps[0].landingPrep / ps[0].flight;
  std::vector<JumpProfile> all = ps;
  all.push_back(profile(1));
  all.push_back(profile(3));
  for (const JumpProfile& p : all) {
    LOCO_CHECK_NEAR(p.tuckDelay / p.flight, tuckDelayShare, 1e-9);
    LOCO_CHECK_NEAR(p.tuckTime / p.flight, tuckTimeShare, 1e-9);
    LOCO_CHECK_NEAR(p.landingPrep / p.flight, landingPrepShare, 1e-9);
    LOCO_CHECK_NEAR(p.armAirTime / p.flight, 1, 1e-9);
    LOCO_CHECK(p.tuckDelay > 0 && p.tuckDelay < 0.1 * p.flight);
    LOCO_CHECK(p.tuckTime > 0.35 * p.flight && p.tuckTime < 0.55 * p.flight);
    LOCO_CHECK(p.tuckTime + p.landingPrep >= p.flight - 1e-9);
  }
  // The trunk leans toward the landing, more the stronger and the farther;
  // the head looks down.
  LOCO_CHECK(increasing({ps[0].airLean, ps[1].airLean, ps[2].airLean}));
  JumpIntent farIntent;
  farIntent.distance = 1.5;
  const JumpProfile far = profile(0, farIntent);
  LOCO_CHECK(far.airLean / far.effort > ps[1].airLean / ps[1].effort && ps[1].gaze > 0);
  // Tuck: proportional, with a cap.
  JumpIntent highIntent;
  highIntent.height = 3;
  LOCO_CHECK(profile(0, highIntent, -2).tuck <= 1.5 * c.jumpTuck + 1e-9);
  LOCO_CHECK(increasing({profileHeight(0, 0.1).landingTime, profile(0).landingTime,
                         profile(0, JumpIntent{}, -0.5).landingTime}));
}
