#include <gtest/gtest.h>

#include "manipulation_manager/core/stand_abort.hpp"

using manipulation_manager::StandAbortRule;

TEST(StandAbort, GivesUpAfterNFailedInARow)
{
  StandAbortRule r(3);
  EXPECT_FALSE(r.onColumn(true));
  EXPECT_FALSE(r.onColumn(true));
  EXPECT_TRUE(r.onColumn(true));
  EXPECT_EQ(r.failedInRow(), 3);
}

TEST(StandAbort, ASuccessOrPartialColumnResetsTheCount)
{
  StandAbortRule r(3);
  EXPECT_FALSE(r.onColumn(true));
  EXPECT_FALSE(r.onColumn(true));
  EXPECT_FALSE(r.onColumn(false));   // done or partial
  EXPECT_FALSE(r.onColumn(true));
  EXPECT_FALSE(r.onColumn(true));
  EXPECT_TRUE(r.onColumn(true));
}

TEST(StandAbort, ZeroOrNegativeDisablesTheRule)
{
  for (const int n : {0, -2}) {
    StandAbortRule r(n);
    for (int i = 0; i < 50; ++i) {
      EXPECT_FALSE(r.onColumn(true));
    }
  }
}
