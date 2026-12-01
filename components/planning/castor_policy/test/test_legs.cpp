#include <gtest/gtest.h>

#include <cmath>
#include <deque>

#include "castor_policy/legs.hpp"

using namespace castor_policy;

namespace {
// castor_hover_falcon/v1's flight.goal_box
const LegConfig kCfg{{-1.0, -1.0, 0.5}, {1.0, 1.0, 1.5}, 0.5};

Vec3 sub(const Vec3 &a, const Vec3 &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

bool inside(const Vec3 &p, const LegConfig &cfg) {
  for (int i = 0; i < 3; ++i) {
    if (p[i] < cfg.box_lo[i] - 1e-9 || p[i] > cfg.box_hi[i] + 1e-9) return false;
  }
  return true;
}
}  // namespace

TEST(Legs, ShortMoveIsOneLegCentredInTheBox) {
  const Legs legs = plan_legs({3.0, -2.0, 1.0}, {3.4, -2.2, 1.2}, kCfg);
  EXPECT_EQ(legs.count, 1);
  EXPECT_TRUE(legs.last());
  const Vec3 o = leg_origin(legs, kCfg);
  // the midpoint (3.2, -2.1, 1.1) lands on the box centre (0, 0, 1)
  const Vec3 mid = sub({3.2, -2.1, 1.1}, o);
  EXPECT_NEAR(mid[0], 0.0, 1e-12);
  EXPECT_NEAR(mid[1], 0.0, 1e-12);
  EXPECT_NEAR(mid[2], 1.0, 1e-12);
}

TEST(Legs, LongMoveSplitsIntoEqualLegsEndingExactlyAtTheGoal) {
  const Vec3 goal{5.0, 5.0, 1.0};
  Legs legs = plan_legs({0.0, 0.0, 1.0}, goal, kCfg);
  ASSERT_EQ(legs.count, 5);  // 5 m in x and y, 1 m legs
  EXPECT_EQ(legs.to(), (Vec3{1.0, 1.0, 1.0}));
  legs.index = 4;
  EXPECT_TRUE(legs.last());
  EXPECT_EQ(legs.to(), goal);
}

TEST(Legs, VerticalMoveUsesTheBoxHeight) {
  // the box is 1 m tall: 0.5 m legs, 3 m of climb
  EXPECT_EQ(plan_legs({0.0, 0.0, 1.0}, {0.0, 0.0, 4.0}, kCfg).count, 6);
}

TEST(Legs, AMoveOfExactlyNSpansIsNLegs) {
  EXPECT_EQ(plan_legs({0.0, 0.0, 1.0}, {3.0, 0.0, 1.0}, kCfg).count, 3);
  EXPECT_EQ(plan_legs({0.0, 0.0, 1.0}, {3.001, 0.0, 1.0}, kCfg).count, 4);
  EXPECT_EQ(plan_legs({0.0, 0.0, 1.0}, {0.0, 0.0, 1.0}, kCfg).count, 1);  // holding still is one leg
}

TEST(Legs, EveryLegStartsAndEndsInsideTheBoxInItsOwnFrame) {
  for (double fraction : {0.25, 0.5, 1.0}) {
    LegConfig cfg = kCfg;
    cfg.fraction = fraction;
    Legs legs = plan_legs({-7.3, 2.1, 0.8}, {4.6, -9.9, 6.2}, cfg);
    for (legs.index = 0; legs.index < legs.count; ++legs.index) {
      const Vec3 o = leg_origin(legs, cfg);
      EXPECT_TRUE(inside(sub(legs.from(), o), cfg)) << fraction << " leg " << legs.index;
      EXPECT_TRUE(inside(sub(legs.to(), o), cfg)) << fraction << " leg " << legs.index;
    }
  }
}

TEST(Legs, ObservationShiftsPositionsOnly) {
  Sample s;
  s.load_position = {10.0, 20.0, 3.0};
  s.own.position = {10.5, 20.0, 5.0};
  s.own.linear_velocity = {0.1, 0.2, 0.3};
  const std::deque<Sample> samples{s};
  const Vec3 goal{11.0, 20.0, 3.0};
  const auto world = observation(samples, {1, 0, 0}, {0.0, 0.0, 0.0}, goal, Quat{});
  const auto local = observation(samples, {1, 0, 0}, {10.0, 20.0, 2.0}, goal, Quat{});
  ASSERT_EQ(local.size(), 45u);
  EXPECT_FLOAT_EQ(local[0], 0.0f);  // load position, shifted
  EXPECT_FLOAT_EQ(local[2], 1.0f);
  EXPECT_FLOAT_EQ(local[15], 0.5f);  // own position, shifted
  EXPECT_FLOAT_EQ(local[17], 3.0f);
  for (int i : {3, 12, 18, 27, 28, 29, 33, 34, 35, 36}) {  // rotation, one-hot, velocity, goal error: unchanged
    EXPECT_FLOAT_EQ(local[i], world[i]) << i;
  }
  EXPECT_FLOAT_EQ(local[33], 1.0f);
}

TEST(Legs, ObservationRendersEveryFrameInTheSameFrame) {
  Sample a, b;
  a.load_position = {0.0, 0.0, 1.0};
  b.load_position = {0.2, 0.0, 1.0};
  const std::deque<Sample> samples{a, b};
  const auto obs = observation(samples, {1}, {0.2, 0.0, 0.0}, {1.2, 0.0, 1.0}, Quat{});
  ASSERT_EQ(obs.size(), 2u * 43u);
  EXPECT_FLOAT_EQ(obs[0], -0.2f);       // older frame, new origin
  EXPECT_FLOAT_EQ(obs[43], 0.0f);       // newer frame
  EXPECT_FLOAT_EQ(obs[31], 1.2f);       // goal error against the current goal in both frames
  EXPECT_FLOAT_EQ(obs[43 + 31], 1.0f);
}
