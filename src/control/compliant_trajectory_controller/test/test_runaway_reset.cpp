#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "compliant_trajectory_controller/runaway_reset.hpp"

using compliant_trajectory_controller::measuredContactOffset;

TEST(RunawayReset, OffsetPutsReferencePlusOffsetAtTheMeasuredPose)
{
  const std::vector<double> ref{0.10, -0.50, 1.00};
  const std::vector<double> cur{0.09, -0.49, 1.20};
  const auto off = measuredContactOffset(cur, ref);
  ASSERT_EQ(off.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(ref[i] + off[i], cur[i], 1e-12);
  }
}

TEST(RunawayReset, AtTheReferenceTheOffsetIsZero)
{
  const std::vector<double> q{0.3, 0.2};
  for (double o : measuredContactOffset(q, q)) {
    EXPECT_DOUBLE_EQ(o, 0.0);
  }
}

TEST(RunawayReset, NonFiniteMeasurementFallsBackToTheReference)
{
  const auto off = measuredContactOffset(
    {std::numeric_limits<double>::quiet_NaN(), 0.5}, {0.1, 0.4});
  EXPECT_DOUBLE_EQ(off[0], 0.0);
  EXPECT_NEAR(off[1], 0.1, 1e-12);
}

TEST(RunawayReset, SizeMismatchGivesZeros)
{
  const auto off = measuredContactOffset({0.1}, {0.1, 0.2});
  ASSERT_EQ(off.size(), 2u);
  EXPECT_DOUBLE_EQ(off[0], 0.0);
  EXPECT_DOUBLE_EQ(off[1], 0.0);
}
