#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "diff_ik_core/normal_force_regulator.hpp"

using namespace diff_ik_core;

namespace
{
constexpr double kDt = 0.002;

NormalForceParams on()
{
  NormalForceParams p;
  p.target_force_n = 10.0;
  p.kp = 0.001;
  p.deadband_n = 0.5;
  p.max_speed = 0.01;
  p.max_offset = 0.02;
  p.filter_tau = 0.0;
  p.contact_force_n = 0.5;
  p.free_space_speed = 0.002;
  p.release_speed = 0.01;
  return p;
}
}  // namespace

TEST(NormalForceRegulator, DefaultIsOffAndSilent)
{
  NormalForceRegulator r;
  EXPECT_FALSE(r.params().enabled());
  for (int i = 0; i < 100; ++i) {
    const auto o = r.step(50.0, true, kDt);
    EXPECT_EQ(o.speed, 0.0);
    EXPECT_EQ(o.offset, 0.0);
    EXPECT_FALSE(o.active);
  }
}

TEST(NormalForceRegulator, RejectsBadParameters)
{
  auto p = on();
  p.max_speed = 0.0;
  EXPECT_THROW(NormalForceRegulator{p}, std::invalid_argument);
  p = on();
  p.kp = -1.0;
  EXPECT_THROW(NormalForceRegulator{p}, std::invalid_argument);
  p = on();
  p.deadband_n = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(NormalForceRegulator{p}, std::invalid_argument);
}

TEST(NormalForceRegulator, TooMuchForceRetreatsTooLittlePresses)
{
  NormalForceRegulator r(on());
  auto o = r.step(15.0, true, kDt);   // 5 N too much
  EXPECT_LT(o.speed, 0.0);
  EXPECT_NEAR(o.speed, 0.001 * (10.0 - 15.0 + 0.5), 1e-12);
  r.reset();
  o = r.step(5.0, true, kDt);
  EXPECT_GT(o.speed, 0.0);
  EXPECT_NEAR(o.speed, 0.001 * (5.0 - 0.5), 1e-12);
}

TEST(NormalForceRegulator, SetTargetChangesTheSetpointAndIgnoresBadValues)
{
  NormalForceRegulator r(on());
  r.setTarget(30.0);
  EXPECT_GT(r.step(10.0, true, kDt).speed, 0.0);
  r.reset();
  r.setTarget(-5.0);
  r.setTarget(std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(r.params().target_force_n, 30.0);
}

TEST(NormalForceRegulator, DeadbandGivesNoCorrection)
{
  NormalForceRegulator r(on());
  for (double f : {9.6, 10.0, 10.4}) {
    const auto o = r.step(f, true, kDt);
    EXPECT_EQ(o.speed, 0.0) << f;
    EXPECT_EQ(o.error, 0.0);
  }
}

TEST(NormalForceRegulator, SpeedIsClamped)
{
  NormalForceRegulator r(on());
  EXPECT_EQ(r.step(80.0, true, kDt).speed, -0.01);
}

TEST(NormalForceRegulator, SpeedAndOffsetAreClamped)
{
  NormalForceRegulator r(on());
  NormalForceOutput o;
  for (int i = 0; i < 20000; ++i) {
    o = r.step(121.0, true, kDt);
    EXPECT_GE(o.speed, -0.01 - 1e-12);
    EXPECT_GE(o.offset, -0.02 - 1e-12);
  }
  EXPECT_NEAR(o.offset, -0.02, 1e-12);
  EXPECT_TRUE(o.saturated);
  EXPECT_EQ(o.speed, 0.0);   // no more speed into the stop
  // a force that now asks for less pressing still releases, then moves back the other way
  o = r.step(0.0, true, kDt);
  EXPECT_GT(o.speed, 0.0);
}

TEST(NormalForceRegulator, FreeSpaceApproachIsCapped)
{
  NormalForceRegulator r(on());
  const auto o = r.step(0.0, true, kDt);   // no contact: wants kp * 9.5 = 0.0095 m/s
  EXPECT_NEAR(o.speed, 0.002, 1e-12);
  EXPECT_TRUE(o.saturated);
}

TEST(NormalForceRegulator, GateOffZeroesAndReleasesOffset)
{
  NormalForceRegulator r(on());
  for (int i = 0; i < 200; ++i) {r.step(30.0, true, kDt);}
  const double built = r.offset();
  ASSERT_LT(built, -0.001);
  auto o = r.step(30.0, false, kDt);
  EXPECT_EQ(o.speed, 0.0);
  EXPECT_FALSE(o.active);
  EXPECT_NEAR(o.offset, built + 0.01 * kDt, 1e-12);   // walking back at release_speed
  for (int i = 0; i < 2000; ++i) {o = r.step(30.0, false, kDt);}
  EXPECT_EQ(o.offset, 0.0);
}

TEST(NormalForceRegulator, NonFiniteForceIsInactiveAndReleasesOffset)
{
  NormalForceRegulator r(on());
  for (int i = 0; i < 100; ++i) {r.step(30.0, true, kDt);}
  const double before = r.offset();
  const auto o = r.step(std::numeric_limits<double>::quiet_NaN(), true, kDt);
  EXPECT_EQ(o.speed, 0.0);
  EXPECT_FALSE(o.active);
  EXPECT_NEAR(r.offset(), before + 0.01 * kDt, 1e-12);   // a dead sensor must not hold the offset
  EXPECT_EQ(r.step(30.0, true, 0.0).speed, 0.0);
}

TEST(NormalForceRegulator, FilterSmoothsAStep)
{
  auto p = on();
  p.filter_tau = 0.1;
  NormalForceRegulator r(p);
  r.step(10.0, true, kDt);
  const auto o = r.step(40.0, true, kDt);
  EXPECT_NEAR(o.filtered_force, 10.0 + kDt / (0.1 + kDt) * 30.0, 1e-9);
  EXPECT_LT(o.filtered_force, 11.0);
}

TEST(NormalForceRegulator, IntegralActionRemovesRemainingError)
{
  auto p = on();
  p.kp = 0.0;
  p.ki = 0.001;
  NormalForceRegulator r(p);
  const auto a = r.step(5.0, true, kDt);
  NormalForceOutput b;
  for (int i = 0; i < 100; ++i) {b = r.step(5.0, true, kDt);}
  EXPECT_GT(b.speed, a.speed);
}

TEST(NormalForceRegulator, ClosedLoopOnASpringSettlesAtTheTarget)
{
  // wall at x = 0 with stiffness k, the reference is 5 mm into the wall: open loop presses k * 0.005 = 100 N
  const double k = 20000.0;
  const double ref_depth = 0.005;
  auto p = on();
  p.target_force_n = 15.0;
  p.kp = 1e-4;   // loop gain kp k = 2 1/s
  p.ki = 0.0;
  p.deadband_n = 0.2;
  p.filter_tau = 0.02;
  NormalForceRegulator r(p);
  double force = 0.0;
  for (int i = 0; i < 20000; ++i) {   // 40 s
    const auto o = r.step(force, true, kDt);
    const double depth = ref_depth + o.offset;   // tool follows the corrected reference exactly
    force = std::max(0.0, k * depth);
  }
  EXPECT_NEAR(force, 15.0, 0.5);
  EXPECT_LT(force, 20.0);
}
