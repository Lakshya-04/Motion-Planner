#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "compliant_trajectory_controller/integration_period.hpp"

using compliant_trajectory_controller::cappedIntegrationPeriod;
using compliant_trajectory_controller::kDefaultMaxIntegrationPeriodS;

TEST(IntegrationPeriod, NominalCycleIsUnchanged)
{
  EXPECT_DOUBLE_EQ(cappedIntegrationPeriod(0.01, 0.015), 0.01);
}

TEST(IntegrationPeriod, OverrunIsCapped)
{
  EXPECT_DOUBLE_EQ(cappedIntegrationPeriod(0.022, 0.015), 0.015);
  EXPECT_DOUBLE_EQ(cappedIntegrationPeriod(1.0, 0.015), 0.015);
}

TEST(IntegrationPeriod, CapOffLeavesThePeriodAlone)
{
  EXPECT_DOUBLE_EQ(cappedIntegrationPeriod(0.05, 0.0), 0.05);
  EXPECT_DOUBLE_EQ(cappedIntegrationPeriod(0.05, -1.0), 0.05);
  EXPECT_DOUBLE_EQ(cappedIntegrationPeriod(0.05, std::numeric_limits<double>::quiet_NaN()), 0.05);
}

TEST(IntegrationPeriod, BadPeriodNeverRunsBackwards)
{
  EXPECT_DOUBLE_EQ(cappedIntegrationPeriod(-0.01, 0.015), 0.0);
  EXPECT_DOUBLE_EQ(cappedIntegrationPeriod(std::numeric_limits<double>::quiet_NaN(), 0.015), 0.0);
  EXPECT_DOUBLE_EQ(cappedIntegrationPeriod(std::numeric_limits<double>::infinity(), 0.015), 0.0);
}

namespace
{
// AdmittanceRule's explicit Euler for one Cartesian channel: v += a*dt; x += v*dt, a = (-D v - K x) / M.
// Returns the spectral radius of that one-step map (> 1 means the offset runs away).
double spectralRadius(double mass, double stiffness, double damping_ratio, double dt)
{
  const double damping = 2.0 * damping_ratio * std::sqrt(stiffness * mass);
  const double a = 1.0 - stiffness / mass * dt * dt;
  const double b = dt * (1.0 - damping / mass * dt);
  const double c = -stiffness / mass * dt;
  const double d = 1.0 - damping / mass * dt;
  const double trace = a + d;
  const double det = a * d - b * c;
  const double disc = trace * trace - 4.0 * det;
  if (disc >= 0.0) {
    const double root = std::sqrt(disc);
    return std::max(std::fabs(trace + root), std::fabs(trace - root)) / 2.0;
  }
  return std::sqrt(det);
}
}  // namespace

// config/jtac_controller.yaml admittance gains. The night runs at 0.5 and 1 cm/s (loop overruns of 25 to 36 ms)
// diverged and spiked to 275 to 300 N; the 2 cm/s run (overruns <= 12 ms) did not.
TEST(IntegrationPeriod, ShippedGainsAreStableAtTheDefaultCapButNotAtObservedOverruns)
{
  struct Axis {double mass, stiffness, zeta;};
  const Axis axes[] = {{16.0, 1000.0, 5.59}, {16.0, 1000.0, 5.59}, {8.0, 300.0, 6.0}};
  for (const auto & ax : axes) {
    EXPECT_LT(spectralRadius(ax.mass, ax.stiffness, ax.zeta, 0.010), 1.0);
    EXPECT_LT(spectralRadius(ax.mass, ax.stiffness, ax.zeta, kDefaultMaxIntegrationPeriodS), 1.0);
  }
  // 30 ms and 36 ms are the longest loops logged in the runs that diverged.
  EXPECT_GT(spectralRadius(16.0, 1000.0, 5.59, 0.030), 1.0);
  EXPECT_GT(spectralRadius(16.0, 1000.0, 5.59, 0.036), 1.0);
  EXPECT_GT(spectralRadius(8.0, 300.0, 6.0, 0.036), 1.0);
  // The cap turns a 36 ms overrun into a stable step.
  EXPECT_DOUBLE_EQ(cappedIntegrationPeriod(0.036, kDefaultMaxIntegrationPeriodS), kDefaultMaxIntegrationPeriodS);
}
