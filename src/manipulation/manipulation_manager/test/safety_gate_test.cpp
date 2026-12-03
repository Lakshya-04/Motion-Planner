#include <gtest/gtest.h>

#include <limits>

#include "manipulation_manager/core/safety_gate.hpp"

namespace manipulation_manager
{

TEST(SafetyGateTest, ParsesOkHoldEstopWithCauses)
{
  auto s = parseSafetyState("OK");
  EXPECT_EQ(s.level, SafetyLevel::kOk);
  EXPECT_TRUE(s.causes.empty());
  s = parseSafetyState("HOLD force_overload,stale_ft");
  EXPECT_EQ(s.level, SafetyLevel::kHold);
  ASSERT_EQ(s.causes.size(), 2u);
  EXPECT_EQ(s.causes[1], "stale_ft");
  s = parseSafetyState("  estop operator_estop \n");
  EXPECT_EQ(s.level, SafetyLevel::kEstop);
  EXPECT_EQ(joinCauses(s.causes), "operator_estop");
  EXPECT_FALSE(s.unparsed);
}

TEST(SafetyGateTest, UnreadableTextIsHoldNeverOk)
{
  for (const char * t : {"", "   ", "OKAY", "fine", "HOLDx a"}) {
    const auto s = parseSafetyState(t);
    EXPECT_EQ(s.level, SafetyLevel::kHold) << t;
    EXPECT_TRUE(s.unparsed) << t;
  }
}

TEST(SafetyGateTest, OkProceeds)
{
  SafetyGate g(5.0);
  EXPECT_EQ(g.decide(parseSafetyState("OK"), 0.0).action, SafetyAction::kProceed);
}

TEST(SafetyGateTest, HoldWaitsThenAbortsAfterTimeout)
{
  SafetyGate g(5.0);
  const auto s = parseSafetyState("HOLD stale_ft");
  auto d = g.decide(s, 10.0);
  EXPECT_EQ(d.action, SafetyAction::kWait);
  EXPECT_NE(d.reason.find("stale_ft"), std::string::npos);
  EXPECT_EQ(g.decide(s, 14.9).action, SafetyAction::kWait);
  d = g.decide(s, 15.0);
  EXPECT_EQ(d.action, SafetyAction::kAbort);
  EXPECT_NE(d.reason.find("hold timeout"), std::string::npos);
}

TEST(SafetyGateTest, HoldClearingResumesAndRestartsTheTimer)
{
  SafetyGate g(5.0);
  const auto hold = parseSafetyState("HOLD stale_ft");
  EXPECT_EQ(g.decide(hold, 0.0).action, SafetyAction::kWait);
  EXPECT_EQ(g.decide(parseSafetyState("OK"), 4.0).action, SafetyAction::kProceed);
  EXPECT_EQ(g.decide(hold, 6.0).action, SafetyAction::kWait);   // a new hold, not 6 s old
  EXPECT_EQ(g.decide(hold, 10.9).action, SafetyAction::kWait);
}

TEST(SafetyGateTest, EstopAbortsAtOnceAndLatchesUntilReset)
{
  SafetyGate g(5.0);
  auto d = g.decide(parseSafetyState("ESTOP force_overload"), 0.0);
  EXPECT_EQ(d.action, SafetyAction::kAbort);
  EXPECT_NE(d.reason.find("force_overload"), std::string::npos);
  EXPECT_EQ(g.decide(parseSafetyState("OK"), 1.0).action, SafetyAction::kAbort);
  g.reset();
  EXPECT_EQ(g.decide(parseSafetyState("OK"), 2.0).action, SafetyAction::kProceed);
}

TEST(SafetyGateTest, HoldEscalatingToEstopAborts)
{
  SafetyGate g(30.0);
  EXPECT_EQ(g.decide(parseSafetyState("HOLD stale_ft"), 0.0).action, SafetyAction::kWait);
  EXPECT_EQ(g.decide(parseSafetyState("ESTOP controller_fault"), 1.0).action, SafetyAction::kAbort);
}

TEST(SafetyGateTest, NonPositiveOrNanTimeoutAbortsOnHold)
{
  for (const double t : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
    SafetyGate g(t);
    EXPECT_EQ(g.decide(parseSafetyState("HOLD x"), 0.0).action, SafetyAction::kAbort);
  }
}

TEST(SafetyGateTest, UnreadableStateWaitsLikeHold)
{
  SafetyGate g(5.0);
  const auto d = g.decide(parseSafetyState("garbage"), 0.0);
  EXPECT_EQ(d.action, SafetyAction::kWait);
  EXPECT_NE(d.reason.find("unreadable"), std::string::npos);
}

}  // namespace manipulation_manager
