#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "sim_mujoco/joint_command_mode.hpp"

using sim_mujoco::JointCommandMode;
using V = std::vector<std::string>;

TEST(JointCommandMode, RuleTable)
{
  EXPECT_FALSE(JointCommandMode::isVelocityMode(false, false));
  EXPECT_FALSE(JointCommandMode::isVelocityMode(true, false));
  EXPECT_TRUE(JointCommandMode::isVelocityMode(false, true));
  EXPECT_FALSE(JointCommandMode::isVelocityMode(true, true));
}

TEST(JointCommandMode, DefaultIsPositionMode)
{
  JointCommandMode m({"j1", "j2"});
  EXPECT_FALSE(m.velocityMode(0));
  EXPECT_FALSE(m.velocityMode(1));
}

TEST(JointCommandMode, VelocityOnlyClaimEntersOnlyThatJoint)
{
  JointCommandMode m({"j1", "j2"});
  const auto entered = m.switchInterfaces({"j1/velocity"}, {});
  ASSERT_EQ(entered.size(), 1u);
  EXPECT_EQ(entered[0], 0u);
  EXPECT_TRUE(m.velocityMode(0));
  EXPECT_FALSE(m.velocityMode(1));
}

TEST(JointCommandMode, EntryHasNoJumpAndThenIntegrates)
{
  JointCommandMode m({"j1"});
  const auto entered = m.switchInterfaces({"j1/velocity"}, {});
  for (auto i : entered) {
    m.seed(i, 0.7);
  }
  // No velocity yet: the target is the measured position (no jump).
  EXPECT_DOUBLE_EQ(m.integrate(0, 0.0, 0.01, 0.7), 0.7);
  double t = 0.0;
  for (int k = 0; k < 100; ++k) {
    t = m.integrate(0, 0.5, 0.01, 0.7 + 0.005 * (k + 1));  // follows freely
  }
  EXPECT_NEAR(t, 0.7 + 0.5, 1e-9);
}

TEST(JointCommandMode, NonFiniteVelocityCountsAsZero)
{
  JointCommandMode m({"j1"});
  m.switchInterfaces({"j1/velocity"}, {});
  m.seed(0, 1.0);
  EXPECT_DOUBLE_EQ(m.integrate(0, std::nan(""), 0.01, 1.0), 1.0);
}

TEST(JointCommandMode, LeavingVelocityModeClears)
{
  JointCommandMode m({"j1"});
  m.switchInterfaces({"j1/velocity"}, {});
  ASSERT_TRUE(m.velocityMode(0));
  const auto entered = m.switchInterfaces({}, {"j1/velocity"});
  EXPECT_TRUE(entered.empty());
  EXPECT_FALSE(m.velocityMode(0));
}

TEST(JointCommandMode, PositionClaimedStaysPositionMode)
{
  JointCommandMode m({"j1"});
  EXPECT_TRUE(m.switchInterfaces({"j1/position"}, {}).empty());
  EXPECT_FALSE(m.velocityMode(0));
}

TEST(JointCommandMode, BothClaimedIsPositionMode)
{
  JointCommandMode m({"j1"});
  EXPECT_TRUE(m.switchInterfaces({"j1/position", "j1/velocity"}, {}).empty());
  EXPECT_FALSE(m.velocityMode(0));
}

TEST(JointCommandMode, PositionReleasedWhileVelocityHeldEntersVelocityMode)
{
  JointCommandMode m({"j1"});
  m.switchInterfaces({"j1/position", "j1/velocity"}, {});
  const auto entered = m.switchInterfaces({}, {"j1/position"});
  ASSERT_EQ(entered.size(), 1u);
  EXPECT_TRUE(m.velocityMode(0));
}

TEST(JointCommandMode, VelocityPlusPositionClaimedLaterLeavesVelocityMode)
{
  JointCommandMode m({"j1"});
  m.switchInterfaces({"j1/velocity"}, {});
  ASSERT_TRUE(m.velocityMode(0));
  m.switchInterfaces({"j1/position"}, {});
  EXPECT_FALSE(m.velocityMode(0));
}

TEST(JointCommandMode, UnknownAndMalformedNamesIgnored)
{
  JointCommandMode m({"j1"});
  EXPECT_TRUE(m.switchInterfaces({"other/velocity", "nonsense", "j1/effort"}, {}).empty());
  EXPECT_FALSE(m.velocityMode(0));
  EXPECT_FALSE(m.velocityMode(5));
}

TEST(JointCommandMode, LeadClampEngagesWhenBlocked)
{
  JointCommandMode m({"j1"});
  m.switchInterfaces({"j1/velocity"}, {});
  m.seed(0, 0.0);
  double t = 0.0;
  for (int k = 0; k < 1000; ++k) {
    t = m.integrate(0, 0.5, 0.01, 0.0);  // measured position stuck at 0
  }
  EXPECT_NEAR(t, JointCommandMode::kMaxLead, 1e-12);
  for (int k = 0; k < 1000; ++k) {
    t = m.integrate(0, -0.5, 0.01, 0.0);
  }
  EXPECT_NEAR(t, -JointCommandMode::kMaxLead, 1e-12);
}

TEST(JointCommandMode, LeadClampInactiveWhenMovingFreely)
{
  JointCommandMode m({"j1"});
  m.switchInterfaces({"j1/velocity"}, {});
  m.seed(0, 0.0);
  double q = 0.0, t = 0.0;
  for (int k = 0; k < 100; ++k) {
    t = m.integrate(0, 0.5, 0.01, q);
    EXPECT_LT(t - q, JointCommandMode::kMaxLead);
    q = t;  // ideal servo
  }
  EXPECT_NEAR(t, 0.5, 1e-9);
}

TEST(JointCommandMode, PositionModeNotClampedBecauseCallerDoesNotIntegrate)
{
  JointCommandMode m({"j1"});
  m.switchInterfaces({"j1/position"}, {});
  EXPECT_FALSE(m.velocityMode(0));  // write() only calls integrate() in velocity mode
}
