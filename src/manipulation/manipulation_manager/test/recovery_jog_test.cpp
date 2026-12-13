#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "manipulation_manager/core/recovery_jog.hpp"

namespace manipulation_manager
{

// Room run 5: three stands were reached with the elbow at -1.59 instead of +1.40 to +1.55 (the arrival state said so); the travel pose check
// compares every joint with the pose the stow aims at.
TEST(RecoveryJogTest, MaxJointDeviationSeesAMirroredElbowAndRefusesMismatches)
{
  const std::vector<double> travel{0.285, 0.0, -1.585, 1.404, -1.376, -1.571, 0.0};
  const std::vector<double> mirrored{0.428, -0.0002, -1.503, -1.587, -1.738, -1.571, -0.001};
  EXPECT_NEAR(maxJointDeviation(travel, travel), 0.0, 1e-12);
  EXPECT_NEAR(maxJointDeviation(mirrored, travel), 2.991, 1e-3);   // the elbow
  const std::vector<double> near{0.30, 0.01, -1.58, 1.41, -1.37, -1.57, 0.02};
  EXPECT_LT(maxJointDeviation(near, travel), 0.3);
  EXPECT_TRUE(std::isinf(maxJointDeviation({0.0}, {0.0, 1.0})));
  EXPECT_TRUE(std::isinf(maxJointDeviation({std::nan("")}, {0.0})));
}

TEST(RecoveryJogTest, AlreadyAtTheGoodStateNeedsNothing)
{
  const auto jog = planRecoveryJog({0.1, 0.2}, {0.1, 0.201}, RecoveryJogParams{});
  EXPECT_TRUE(jog.ok);
  EXPECT_FALSE(jog.needed);
  EXPECT_TRUE(jog.points.empty());
}

TEST(RecoveryJogTest, StepsAreSmallAndEndAtTheTarget)
{
  RecoveryJogParams p;
  const std::vector<double> cur{0.0, 0.0, 1.0};
  const std::vector<double> good{0.5, -0.2, 1.0};
  const auto jog = planRecoveryJog(cur, good, p);
  ASSERT_TRUE(jog.ok);
  ASSERT_TRUE(jog.needed);
  std::vector<double> prev = cur;
  double prev_t = 0.0;
  for (const auto & pt : jog.points) {
    for (size_t i = 0; i < cur.size(); ++i) {
      EXPECT_LE(std::fabs(pt.positions[i] - prev[i]), p.max_step_rad * 1.51);   // smoothstep peak slope 1.5
    }
    EXPECT_GT(pt.time_from_start_s, prev_t);
    prev = pt.positions;
    prev_t = pt.time_from_start_s;
  }
  for (size_t i = 0; i < cur.size(); ++i) {
    EXPECT_NEAR(jog.points.back().positions[i], good[i], 1e-12);
  }
}

TEST(RecoveryJogTest, SpeedStaysUnderTheLimit)
{
  RecoveryJogParams p;
  p.max_speed = 0.1;
  const auto jog = planRecoveryJog({0.0, 0.0}, {1.0, 0.0}, p);
  ASSERT_TRUE(jog.ok);
  double prev_t = 0.0;
  double prev_q = 0.0;
  for (const auto & pt : jog.points) {
    const double v = std::fabs(pt.positions[0] - prev_q) / (pt.time_from_start_s - prev_t);
    EXPECT_LE(v, p.max_speed * 1.6);   // per step; the peak slope of the ramp is 1.5 times the mean
    prev_t = pt.time_from_start_s;
    prev_q = pt.positions[0];
  }
}

TEST(RecoveryJogTest, TargetIsKeptInsideTheLimits)
{
  RecoveryJogParams p;
  p.lower = {0.0, -3.0};
  p.upper = {1.5, 3.0};
  p.limit_margin = 0.02;
  const auto jog = planRecoveryJog({-0.0015, 0.0}, {0.0, 0.0}, p);   // lift sat below its lower stop
  ASSERT_TRUE(jog.ok);
  ASSERT_TRUE(jog.needed);
  EXPECT_DOUBLE_EQ(jog.target[0], 0.02);
}

TEST(RecoveryJogTest, LiftBelowItsStopWithTheGoodStateAlsoThereIsJoggedInside)
{
  // the observed jam: the lift sat 1.56 mm below its lower stop at the end of a column, and the last good state
  // (the dock pose) had the same lift value: the jog still has to move it inside (MoveIt refuses the start state)
  RecoveryJogParams p;
  p.lower = {0.0};
  p.upper = {1.5};
  p.limit_margin = 0.01;
  const auto jog = planRecoveryJog({-0.00156, 0.3, -1.2}, {-0.00155, 0.3, -1.2}, p);
  ASSERT_TRUE(jog.ok);
  ASSERT_TRUE(jog.needed);
  EXPECT_DOUBLE_EQ(jog.points.back().positions[0], 0.01);
  EXPECT_DOUBLE_EQ(jog.points.back().positions[1], 0.3);   // joints beyond the limits' length are not limited
}

TEST(RecoveryJogTest, TooFarIsRefused)
{
  const auto jog = planRecoveryJog({0.0}, {3.0}, RecoveryJogParams{});
  EXPECT_FALSE(jog.ok);
  EXPECT_FALSE(jog.reason.empty());
}

TEST(RecoveryJogTest, SizeMismatchAndEmptyAreRefused)
{
  EXPECT_FALSE(planRecoveryJog({}, {}, RecoveryJogParams{}).ok);
  EXPECT_FALSE(planRecoveryJog({0.0}, {0.0, 1.0}, RecoveryJogParams{}).ok);
}

TEST(RecoveryJogTest, NearJointLimits)
{
  EXPECT_TRUE(nearJointLimits({0.005}, {0.0}, {1.5}, 0.01));
  EXPECT_TRUE(nearJointLimits({1.499}, {0.0}, {1.5}, 0.01));
  EXPECT_FALSE(nearJointLimits({0.7}, {0.0}, {1.5}, 0.01));
  EXPECT_FALSE(nearJointLimits({0.7}, {}, {}, 0.01));
}

}  // namespace manipulation_manager
