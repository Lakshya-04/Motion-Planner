#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "chain_helper.hpp"
#include "diff_ik_core/cartesian_tracker.hpp"
#include "diff_ik_core/null_space_costs.hpp"

using namespace diff_ik_core;
using namespace chain_test;

namespace
{
const double kDt = 0.002;

TrackerParams paramsFor(int n, double gain, double max_speed = 0.2)
{
  TrackerParams p;
  p.limits.q_min = Eigen::VectorXd::Constant(n, -10.0);   // over 2*pi: no position stop
  p.limits.q_max = Eigen::VectorXd::Constant(n, 10.0);
  p.limits.qd_max = Eigen::VectorXd::Constant(n, 2.0);
  p.limits.qdd_max = Eigen::VectorXd::Constant(n, std::numeric_limits<double>::infinity());
  p.dt = kDt;
  p.posture.gain = gain;
  p.posture.max_speed = max_speed;
  return p;
}

const Eigen::VectorXd kQ7 = vec({0.2, 0.3, -1.2, 1.4, -0.7, 0.9, 0.4});

// Kinematic loop along +y for `steps` steps; the posture target (if any) is the start configuration.
struct StrokeResult
{
  Eigen::VectorXd q_end;
  double worst_pos_err = 0.0;
  double posture_end = 0.0;
};

StrokeResult run(double gain, bool with_target, int steps = 1500)
{
  const Chain c = liftArm6();
  CartesianTracker trk(paramsFor(7, gain));
  const Eigen::Isometry3d start = toolPoseFromFlange(c.fk(kQ7), ToolOffset{});
  Eigen::VectorXd q = kQ7;
  StrokeResult r;
  for (int k = 0; k < steps; ++k) {
    TrackerReference ref;
    ref.pose = start;
    ref.pose.translation() += Eigen::Vector3d(0.0, 0.05 * std::min(k * kDt, 4.0), 0.0);
    ref.twist.head<3>() = Eigen::Vector3d(0.0, k * kDt < 4.0 ? 0.05 : 0.0, 0.0);
    if (with_target) {trk.setPostureTarget(kQ7);}
    const TrackerOutput o = trk.step(q, c.jacobian(q), c.fk(q), ref);
    EXPECT_TRUE(o.ok());
    q = o.q_next;
    r.worst_pos_err = std::max(r.worst_pos_err, o.position_error);
  }
  r.q_end = q;
  r.posture_end = (q - kQ7).norm();
  return r;
}
}  // namespace

TEST(JointPostureCost, PullsTowardsTargetAndIsZeroWithout)
{
  JointPostureCost cost(2.0, 10.0);
  const Eigen::VectorXd q = vec({0.0, 1.0}), lo = vec({-5, -5}), hi = vec({5, 5});
  EXPECT_EQ(cost.ascent(q, lo, hi).norm(), 0.0);
  cost.setTarget(vec({0.5, 0.5}));
  const JointVector g = cost.ascent(q, lo, hi);
  EXPECT_NEAR(g(0), 1.0, 1e-12);
  EXPECT_NEAR(g(1), -1.0, 1e-12);
  cost.clearTarget();
  EXPECT_EQ(cost.ascent(q, lo, hi).norm(), 0.0);
}

TEST(JointPostureCost, ContinuousJointsTakeTheShortestWayRound)
{
  JointPostureCost cost(1.0, 10.0, Eigen::VectorXd(), {true, false});
  const Eigen::VectorXd lo = vec({-5, -5}), hi = vec({5, 5});
  // q = 3.0 rad, target = -3.0 rad: the short way is +0.283 rad across the wrap; the limited joint goes the long way
  cost.setTarget(vec({-3.0, -3.0}));
  const JointVector g = cost.ascent(vec({3.0, 3.0}), lo, hi);
  EXPECT_NEAR(g(0), 2.0 * M_PI - 6.0, 1e-12);
  EXPECT_NEAR(g(1), -6.0, 1e-12);
  EXPECT_NEAR(cost.error(vec({3.0, 3.0}))(0), 2.0 * M_PI - 6.0, 1e-12);
}

TEST(JointPostureCost, SpeedIsLimitedAndBadTargetClears)
{
  JointPostureCost cost(10.0, 0.3);
  const Eigen::VectorXd q = vec({0.0, 0.0}), lo = vec({-5, -5}), hi = vec({5, 5});
  cost.setTarget(vec({1.0, 1.0}));
  EXPECT_NEAR(cost.ascent(q, lo, hi).norm(), 0.3, 1e-12);
  cost.setTarget(vec({std::nan(""), 1.0}));
  EXPECT_FALSE(cost.active());
  cost.setTarget(vec({1.0, 1.0}));
  EXPECT_EQ(cost.ascent(vec({0.0, 0.0, 0.0}), lo, hi).norm(), 0.0);   // size mismatch
}

TEST(CartesianTrackerPosture, KeepsTcpTrackingAndStaysCloserToThePlannedPosture)
{
  const StrokeResult plain = run(0.0, false);
  const StrokeResult with = run(1.0, true);
  EXPECT_LT(plain.worst_pos_err, 2e-3);
  EXPECT_LT(with.worst_pos_err, 2e-3);   // the posture term does not disturb the task
  EXPECT_LT(with.posture_end, plain.posture_end);
}

TEST(CartesianTrackerPosture, ReportsPostureErrorOnlyWithATarget)
{
  const Chain c = liftArm6();
  CartesianTracker trk(paramsFor(7, 1.0));
  TrackerReference ref;
  ref.pose = toolPoseFromFlange(c.fk(kQ7), ToolOffset{});
  TrackerOutput o = trk.step(kQ7, c.jacobian(kQ7), c.fk(kQ7), ref);
  EXPECT_TRUE(std::isnan(o.posture_error));
  Eigen::VectorXd target = kQ7;
  target(2) += 0.1;
  target(5) -= 0.2;
  trk.setPostureTarget(target);
  o = trk.step(kQ7, c.jacobian(kQ7), c.fk(kQ7), ref);
  EXPECT_NEAR(o.posture_error, std::sqrt(0.05), 1e-9);
  trk.clearPostureTarget();
  o = trk.step(kQ7, c.jacobian(kQ7), c.fk(kQ7), ref);
  EXPECT_TRUE(std::isnan(o.posture_error));
}

TEST(CartesianTrackerPosture, GainZeroIgnoresTheTarget)
{
  const Chain c = liftArm6();
  CartesianTracker trk(paramsFor(7, 0.0));
  trk.setPostureTarget(kQ7);
  EXPECT_FALSE(trk.hasPostureTarget());
  TrackerReference ref;
  ref.pose = toolPoseFromFlange(c.fk(kQ7), ToolOffset{});
  const TrackerOutput o = trk.step(kQ7, c.jacobian(kQ7), c.fk(kQ7), ref);
  EXPECT_TRUE(std::isnan(o.posture_error));
}
