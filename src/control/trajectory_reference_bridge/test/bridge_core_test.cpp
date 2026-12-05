#include <gtest/gtest.h>

#include <cmath>

#include "chain_helper.hpp"
#include "diff_ik_core/pose_error.hpp"
#include "trajectory_reference_bridge/bridge_core.hpp"

using namespace trajectory_reference_bridge;
using Eigen::VectorXd;

namespace
{
const std::vector<std::string> kJoints = {"lift", "j1", "j2", "j3", "j4", "j5", "j6"};

BridgeConfig makeConfig(const chain_test::Chain & chain)
{
  BridgeConfig cfg;
  cfg.joints = kJoints;
  cfg.fk = [chain](const VectorXd & q, Eigen::Isometry3d & T) {
      T = chain.fk(q);
      return true;
    };
  cfg.tool.xyz = Eigen::Vector3d(0.0, 0.01, 0.09);
  cfg.tool.rpy = Eigen::Vector3d(0.0, 0.1, 0.0);
  return cfg;
}

// Two segments, with velocities (smooth), times 0, 1, 2 s, in the configured joint order.
JointTrajectory makeTrajectory(bool velocities = true)
{
  JointTrajectory tr;
  tr.joint_names = kJoints;
  const VectorXd q0 = chain_test::vec({0.0, 0.1, -0.5, 0.6, 0.2, 0.4, 0.0});
  const VectorXd q1 = chain_test::vec({0.1, 0.3, -0.4, 0.7, 0.1, 0.5, 0.2});
  const VectorXd q2 = chain_test::vec({0.2, 0.4, -0.6, 0.5, 0.3, 0.3, 0.1});
  const VectorXd v1 = chain_test::vec({0.1, 0.1, 0.0, -0.05, -0.1, 0.0, 0.1});
  const VectorXd z = VectorXd::Zero(7);
  tr.points = {{0.0, q0, velocities ? z : VectorXd()}, {1.0, q1, velocities ? v1 : VectorXd()},
    {2.0, q2, velocities ? z : VectorXd()}};
  return tr;
}
}  // namespace

TEST(Sampler, ReordersJointsAndHoldsTheEnds)
{
  JointTrajectory tr = makeTrajectory();
  // goal lists the joints reversed: positions must follow the names
  std::reverse(tr.joint_names.begin(), tr.joint_names.end());
  for (auto & p : tr.points) {p.positions = p.positions.reverse().eval(); p.velocities = p.velocities.reverse().eval();}
  TrajectorySampler s;
  ASSERT_EQ(s.set(tr, kJoints), "");
  EXPECT_DOUBLE_EQ(s.duration(), 2.0);
  VectorXd q, qd;
  s.sample(0.0, q, qd);
  EXPECT_NEAR((q - makeTrajectory().points[0].positions).norm(), 0.0, 1e-12);
  s.sample(1.0, q, qd);
  EXPECT_NEAR((q - makeTrajectory().points[1].positions).norm(), 0.0, 1e-12);
  EXPECT_NEAR((qd - makeTrajectory().points[1].velocities).norm(), 0.0, 1e-9);
  s.sample(5.0, q, qd);
  EXPECT_NEAR((q - makeTrajectory().points[2].positions).norm(), 0.0, 1e-12);
  EXPECT_EQ(qd.norm(), 0.0);
}

TEST(Sampler, VelocityIsTheDerivativeOfPosition)
{
  TrajectorySampler s;
  ASSERT_EQ(s.set(makeTrajectory(), kJoints), "");
  for (double t : {0.2, 0.7, 1.3, 1.8}) {
    VectorXd qa, qb, qd, tmp;
    s.sample(t - 1e-6, qa, tmp);
    s.sample(t + 1e-6, qb, tmp);
    s.sample(t, tmp, qd);
    EXPECT_NEAR(((qb - qa) / 2e-6 - qd).norm(), 0.0, 1e-5) << t;
  }
}

TEST(Sampler, LinearWithoutVelocities)
{
  TrajectorySampler s;
  const JointTrajectory tr = makeTrajectory(false);
  ASSERT_EQ(s.set(tr, kJoints), "");
  VectorXd q, qd;
  s.sample(0.5, q, qd);
  EXPECT_NEAR((q - 0.5 * (tr.points[0].positions + tr.points[1].positions)).norm(), 0.0, 1e-12);
  EXPECT_NEAR((qd - (tr.points[1].positions - tr.points[0].positions)).norm(), 0.0, 1e-12);
}

TEST(Sampler, RejectsBadGoals)
{
  TrajectorySampler s;
  JointTrajectory tr = makeTrajectory();
  tr.joint_names[2] = "other";
  EXPECT_NE(s.set(tr, kJoints), "");
  tr = makeTrajectory();
  tr.points.clear();
  EXPECT_NE(s.set(tr, kJoints), "");
  tr = makeTrajectory();
  tr.points[2].time_from_start = 1.0;   // not increasing
  EXPECT_NE(s.set(tr, kJoints), "");
  tr = makeTrajectory();
  tr.points[1].positions(3) = std::nan("");
  EXPECT_NE(s.set(tr, kJoints), "");
  tr = makeTrajectory();
  tr.points[1].positions.conservativeResize(6);
  EXPECT_NE(s.set(tr, kJoints), "");
}

TEST(Execution, ReferencePoseIsTheToolForwardKinematics)
{
  const auto chain = chain_test::liftArm6();
  TrajectoryExecution ex(makeConfig(chain));
  std::string msg;
  ASSERT_EQ(ex.start(makeTrajectory(), Tolerances{}, 10.0, msg), Code::None) << msg;
  TrajectorySampler s;
  ASSERT_EQ(s.set(makeTrajectory(), kJoints), "");
  for (double t : {0.0, 0.4, 1.3, 1.55, 1.99}) {
    const Step st = ex.update(10.0 + t, nullptr);
    ASSERT_EQ(st.state, State::Running);
    ASSERT_TRUE(st.has_reference);
    VectorXd q, qd;
    s.sample(t, q, qd);
    const Eigen::Isometry3d want = diff_ik_core::toolPoseFromFlange(chain.fk(q), makeConfig(chain).tool);
    EXPECT_NEAR((st.reference.pose.translation() - want.translation()).norm(), 0.0, 1e-12);
    EXPECT_NEAR(diff_ik_core::poseError(st.reference.pose, want).tail<3>().norm(), 0.0, 1e-9);
    EXPECT_NEAR((st.desired - q).norm(), 0.0, 1e-12);
    // the twist is the contact Jacobian times qd, to the accuracy of the difference (not at a knot, where q'' jumps)
    const diff_ik_core::Jacobian6 J = diff_ik_core::shiftJacobianToTool(
      chain.jacobian(q), chain.fk(q).linear(), makeConfig(chain).tool);
    const diff_ik_core::Vector6d v = J * qd;
    EXPECT_NEAR((st.reference.twist - v).norm(), 0.0, 5e-4) << "t=" << t;
  }
}

TEST(Execution, SucceedsAtTheEndWithinTolerance)
{
  const auto chain = chain_test::liftArm6();
  TrajectoryExecution ex(makeConfig(chain));
  std::string msg;
  const JointTrajectory tr = makeTrajectory();
  ASSERT_EQ(ex.start(tr, Tolerances{}, 0.0, msg), Code::None);
  VectorXd q_end = tr.points[2].positions;
  Step st = ex.update(1.0, &q_end);   // not at the end yet: running, even though the arm is already there
  EXPECT_EQ(st.state, State::Running);
  st = ex.update(2.001, &q_end);
  EXPECT_EQ(st.state, State::Succeeded);
  EXPECT_TRUE(st.terminal);
  ASSERT_TRUE(st.has_reference);
  EXPECT_EQ(st.reference.twist.norm(), 0.0);
  EXPECT_NEAR(st.position_error, 0.0, 1e-12);
  EXPECT_EQ(ex.update(3.0, &q_end).state, State::Succeeded);   // finished goals stay finished, no reference
  EXPECT_FALSE(ex.update(3.0, &q_end).has_reference);
}

TEST(Execution, TimesOutWhenTheGoalIsNotReached)
{
  const auto chain = chain_test::liftArm6();
  TrajectoryExecution ex(makeConfig(chain));
  std::string msg;
  const JointTrajectory tr = makeTrajectory();
  Tolerances tol;
  tol.goal_time = 1.0;
  ASSERT_EQ(ex.start(tr, tol, 0.0, msg), Code::None);
  VectorXd q_start = tr.points[0].positions;   // the arm never moves
  EXPECT_EQ(ex.update(2.5, &q_start).state, State::Running);    // inside the goal time, still trying
  const Step st = ex.update(3.01, &q_start);
  EXPECT_EQ(st.state, State::Aborted);
  EXPECT_EQ(st.code, Code::GoalToleranceViolated);
  EXPECT_TRUE(st.terminal);
  ASSERT_TRUE(st.has_reference);   // hold where the tool is, not at the unreachable goal
  const Eigen::Isometry3d here = diff_ik_core::toolPoseFromFlange(chain.fk(q_start), makeConfig(chain).tool);
  EXPECT_NEAR((st.reference.pose.translation() - here.translation()).norm(), 0.0, 1e-12);
  EXPECT_EQ(st.reference.twist.norm(), 0.0);
}

TEST(Execution, NoJointStateAtTheEndEndsByTimeout)
{
  TrajectoryExecution ex(makeConfig(chain_test::liftArm6()));
  std::string msg;
  Tolerances tol;
  tol.goal_time = 0.5;
  ASSERT_EQ(ex.start(makeTrajectory(), tol, 0.0, msg), Code::None);
  EXPECT_EQ(ex.update(2.2, nullptr).state, State::Running);
  const Step st = ex.update(2.6, nullptr);
  EXPECT_EQ(st.state, State::Aborted);
  EXPECT_FALSE(st.has_reference);   // nothing measured, nothing to hold
}

TEST(Execution, PathToleranceAbortsInTaskSpace)
{
  const auto chain = chain_test::liftArm6();
  TrajectoryExecution ex(makeConfig(chain));
  std::string msg;
  const JointTrajectory tr = makeTrajectory();
  Tolerances tol;
  tol.path_position = 0.02;
  ASSERT_EQ(ex.start(tr, tol, 0.0, msg), Code::None);
  VectorXd q = tr.points[0].positions;
  EXPECT_EQ(ex.update(0.0, &q).state, State::Running);   // on the start, no error
  const Step st = ex.update(1.5, &q);                    // the arm stayed, the reference moved on
  EXPECT_EQ(st.state, State::Aborted);
  EXPECT_EQ(st.code, Code::PathToleranceViolated);
}

TEST(Execution, JointToleranceOnlyWhenGiven)
{
  const auto chain = chain_test::liftArm6();
  const JointTrajectory tr = makeTrajectory();
  VectorXd q = tr.points[2].positions;
  q(0) += 0.05;   // only the lift is off, the tool pose error is ~0.05 m
  Tolerances loose;
  loose.goal_position = 0.5;
  loose.goal_orientation = 0.5;
  {
    TrajectoryExecution ex(makeConfig(chain));
    std::string msg;
    ASSERT_EQ(ex.start(tr, loose, 0.0, msg), Code::None);
    EXPECT_EQ(ex.update(2.1, &q).state, State::Succeeded);
  }
  {
    TrajectoryExecution ex(makeConfig(chain));
    std::string msg;
    Tolerances tight = loose;
    tight.joint_goal = std::vector<double>(7, 0.01);
    tight.goal_time = 0.2;
    ASSERT_EQ(ex.start(tr, tight, 0.0, msg), Code::None);
    EXPECT_EQ(ex.update(2.1, &q).state, State::Running);
    EXPECT_EQ(ex.update(2.3, &q).state, State::Aborted);
  }
}

TEST(Execution, CancelHoldsAtTheMeasuredPose)
{
  const auto chain = chain_test::liftArm6();
  TrajectoryExecution ex(makeConfig(chain));
  std::string msg;
  const JointTrajectory tr = makeTrajectory();
  ASSERT_EQ(ex.start(tr, Tolerances{}, 0.0, msg), Code::None);
  VectorXd q = tr.points[1].positions;
  ASSERT_EQ(ex.update(0.8, &q).state, State::Running);
  const Step st = ex.cancel(&q);
  EXPECT_EQ(st.state, State::Canceled);
  EXPECT_TRUE(st.terminal);
  ASSERT_TRUE(st.has_reference);
  EXPECT_EQ(st.reference.twist.norm(), 0.0);
  const Eigen::Isometry3d here = diff_ik_core::toolPoseFromFlange(chain.fk(q), makeConfig(chain).tool);
  EXPECT_NEAR((st.reference.pose.translation() - here.translation()).norm(), 0.0, 1e-12);
  EXPECT_EQ(ex.state(), State::Canceled);
  EXPECT_FALSE(ex.update(0.9, &q).has_reference);
  EXPECT_FALSE(ex.cancel(&q).terminal);   // nothing left to cancel
}

TEST(Execution, CancelWithoutJointStateSendsNoReference)
{
  TrajectoryExecution ex(makeConfig(chain_test::liftArm6()));
  std::string msg;
  ASSERT_EQ(ex.start(makeTrajectory(), Tolerances{}, 0.0, msg), Code::None);
  const Step st = ex.cancel(nullptr);
  EXPECT_EQ(st.state, State::Canceled);
  EXPECT_FALSE(st.has_reference);
}

TEST(Execution, RejectsGoalsItCannotRun)
{
  TrajectoryExecution ex(makeConfig(chain_test::liftArm6()));
  std::string msg;
  JointTrajectory tr = makeTrajectory();
  tr.joint_names[0] = "wrong";
  EXPECT_EQ(ex.start(tr, Tolerances{}, 0.0, msg), Code::InvalidJoints);
  EXPECT_EQ(ex.state(), State::Idle);
  tr = makeTrajectory();
  tr.points.clear();
  EXPECT_EQ(ex.start(tr, Tolerances{}, 0.0, msg), Code::InvalidGoal);
  Tolerances bad;
  bad.joint_goal = {0.1, 0.1};
  EXPECT_EQ(ex.start(makeTrajectory(), bad, 0.0, msg), Code::InvalidGoal);
  BridgeConfig cfg = makeConfig(chain_test::liftArm6());
  cfg.fk = [](const VectorXd &, Eigen::Isometry3d &) {return false;};
  TrajectoryExecution broken(cfg);
  EXPECT_EQ(broken.start(makeTrajectory(), Tolerances{}, 0.0, msg), Code::InvalidGoal);
}

// ---- tracking gate ----

namespace
{
BridgeConfig gatedConfig(double cap = 4.0)
{
  BridgeConfig cfg = makeConfig(chain_test::liftArm6());
  cfg.gate.enabled = true;
  cfg.gate.error_low = 0.02;
  cfg.gate.error_high = 0.10;
  cfg.gate.max_goal_wall_time_factor = cap;
  return cfg;
}
}  // namespace

TEST(Gate, RateIsOneBelowLowZeroAboveHighLinearBetween)
{
  const GateConfig g = gatedConfig().gate;
  EXPECT_DOUBLE_EQ(TrajectoryExecution::gateRate(g, {0.0, 0.0}), 1.0);
  EXPECT_DOUBLE_EQ(TrajectoryExecution::gateRate(g, {0.02, 0.01}), 1.0);
  EXPECT_DOUBLE_EQ(TrajectoryExecution::gateRate(g, {0.10, 0.0}), 0.0);
  EXPECT_DOUBLE_EQ(TrajectoryExecution::gateRate(g, {0.0, 0.5}), 0.0);
  EXPECT_NEAR(TrajectoryExecution::gateRate(g, {0.06, 0.0}), 0.5, 1e-12);
  EXPECT_NEAR(TrajectoryExecution::gateRate(g, {0.0, 0.08}), 0.25, 1e-12);   // the worse of the two decides
  GateConfig off = g;
  off.enabled = false;
  EXPECT_DOUBLE_EQ(TrajectoryExecution::gateRate(off, {1.0, 1.0}), 1.0);
  EXPECT_DOUBLE_EQ(TrajectoryExecution::gateRate(g, {std::nan(""), 0.0}), 1.0);
}

TEST(Gate, NoGatingWhenTheErrorIsLow)
{
  TrajectoryExecution ex(gatedConfig());
  std::string msg;
  ASSERT_EQ(ex.start(makeTrajectory(), Tolerances{}, 10.0, msg), Code::None);
  const TrackingError e{0.005, 0.01};
  Step st;
  for (int i = 1; i <= 100; ++i) {st = ex.update(10.0 + 0.01 * i, nullptr, &e);}
  EXPECT_NEAR(st.time, 1.0, 1e-9);
  EXPECT_DOUBLE_EQ(ex.rate(), 1.0);
}

TEST(Gate, HoldsTheReferenceWhenTheErrorIsHigh)
{
  TrajectoryExecution ex(gatedConfig());
  std::string msg;
  ASSERT_EQ(ex.start(makeTrajectory(), Tolerances{}, 0.0, msg), Code::None);
  const TrackingError good{0.0, 0.0}, bad{0.2, 0.0};
  Step st;
  for (int i = 1; i <= 50; ++i) {st = ex.update(0.01 * i, nullptr, &good);}
  const double t_half = st.time;
  const Eigen::Vector3d p_half = st.reference.pose.translation();
  for (int i = 51; i <= 150; ++i) {
    st = ex.update(0.01 * i, nullptr, &bad);
    EXPECT_DOUBLE_EQ(st.time, t_half);
    EXPECT_EQ(st.reference.pose.translation(), p_half);
    EXPECT_EQ(st.reference.twist.norm(), 0.0);
  }
  EXPECT_EQ(st.state, State::Running);
  EXPECT_DOUBLE_EQ(ex.rate(), 0.0);
}

TEST(Gate, PartialRateSlowsTheClock)
{
  TrajectoryExecution ex(gatedConfig());
  std::string msg;
  ASSERT_EQ(ex.start(makeTrajectory(), Tolerances{}, 0.0, msg), Code::None);
  const TrackingError mid{0.06, 0.0};   // rate 0.5
  Step st;
  for (int i = 1; i <= 100; ++i) {st = ex.update(0.01 * i, nullptr, &mid);}
  EXPECT_NEAR(st.time, 0.5, 1e-9);
  EXPECT_NEAR(ex.rate(), 0.5, 1e-12);
}

TEST(Gate, TwistIsScaledByTheRate)
{
  const auto chain = chain_test::liftArm6();
  TrajectoryExecution full(gatedConfig()), slow(gatedConfig());
  std::string msg;
  ASSERT_EQ(full.start(makeTrajectory(), Tolerances{}, 0.0, msg), Code::None);
  ASSERT_EQ(slow.start(makeTrajectory(), Tolerances{}, 0.0, msg), Code::None);
  // bring both to the same trajectory time 0.8: full in 0.8 s at rate 1, slow in 1.6 s at rate 0.5
  const TrackingError one{0.0, 0.0}, half{0.06, 0.0};
  Step a, b;
  for (int i = 1; i <= 80; ++i) {a = full.update(0.01 * i, nullptr, &one);}
  for (int i = 1; i <= 160; ++i) {b = slow.update(0.01 * i, nullptr, &half);}
  ASSERT_NEAR(a.time, b.time, 1e-9);
  ASSERT_GT(a.reference.twist.norm(), 1e-3);
  EXPECT_NEAR((b.reference.twist - 0.5 * a.reference.twist).norm(), 0.0, 1e-12);
  EXPECT_NEAR((a.reference.pose.translation() - b.reference.pose.translation()).norm(), 0.0, 1e-12);
}

TEST(Gate, ClockNeverRunsBackwards)
{
  TrajectoryExecution ex(gatedConfig());
  std::string msg;
  ASSERT_EQ(ex.start(makeTrajectory(), Tolerances{}, 0.0, msg), Code::None);
  const TrackingError mid{0.05, 0.0};
  double prev = -1.0;
  double now = 0.0;
  for (int i = 0; i < 200; ++i) {
    now += (i % 7 == 3) ? -0.02 : 0.01;   // an occasional step back in wall time, and a varying error
    const TrackingError e{0.0 + 0.001 * (i % 90), 0.0};
    const Step st = ex.update(now, nullptr, i % 2 ? &e : &mid);
    if (st.state != State::Running) {break;}
    EXPECT_GE(st.time, prev);
    prev = st.time;
  }
}

TEST(Gate, GoalStillSucceedsWhenTrackingRecovers)
{
  TrajectoryExecution ex(gatedConfig());
  std::string msg;
  const JointTrajectory tr = makeTrajectory();
  ASSERT_EQ(ex.start(tr, Tolerances{}, 0.0, msg), Code::None);
  const VectorXd q_end = tr.points[2].positions;
  const TrackingError bad{0.2, 0.0}, good{0.0, 0.0};
  Step st;
  double now = 0.0;
  for (int i = 0; i < 300; ++i) {now += 0.01; st = ex.update(now, nullptr, &bad);}   // 3 s held (tau stays 0)
  ASSERT_EQ(st.state, State::Running);
  EXPECT_DOUBLE_EQ(st.time, 0.0);
  while (now < 5.0 && st.state == State::Running) {
    now += 0.01;
    st = ex.update(now, &q_end, &good);
  }
  EXPECT_EQ(st.state, State::Succeeded);
  EXPECT_NEAR(now, 3.0 + 2.0, 0.02);   // the trajectory time ran its 2 s after the hold
}

TEST(Gate, AbortsAtTheWallTimeCapWhenTheErrorStaysHigh)
{
  TrajectoryExecution ex(gatedConfig(3.0));
  std::string msg;
  Tolerances tol;
  tol.goal_time = 1.0;   // cap = 3 * (2 + 1) = 9 s
  const JointTrajectory tr = makeTrajectory();
  ASSERT_EQ(ex.start(tr, tol, 0.0, msg), Code::None);
  VectorXd q = tr.points[0].positions;
  const TrackingError bad{0.5, 0.0};
  Step st = ex.update(8.9, &q, &bad);
  EXPECT_EQ(st.state, State::Running);
  st = ex.update(9.01, &q, &bad);
  EXPECT_EQ(st.state, State::Aborted);
  EXPECT_EQ(st.code, Code::GoalToleranceViolated);
  EXPECT_TRUE(st.terminal);
  ASSERT_TRUE(st.has_reference);
  EXPECT_EQ(st.reference.twist.norm(), 0.0);
}

TEST(Stall, AbortsWhenTheGateStaysClosedAndTheErrorDoesNotShrink)
{
  BridgeConfig cfg = gatedConfig(100.0);
  cfg.gate.stall_timeout = 20.0;
  TrajectoryExecution ex(cfg);
  std::string msg;
  Tolerances tol;
  tol.goal_time = 1.0;
  const JointTrajectory tr = makeTrajectory();
  ASSERT_EQ(ex.start(tr, tol, 0.0, msg), Code::None);
  VectorXd q = tr.points[0].positions;
  const TrackingError bad{0.5, 0.1};
  Step st;
  for (double now = 0.5; now <= 20.4; now += 0.5) {
    st = ex.update(now, &q, &bad);
    ASSERT_EQ(st.state, State::Running) << now;
  }
  st = ex.update(21.0, &q, &bad);   // gate closed since 0.5 s, 20.5 s without progress
  EXPECT_EQ(st.state, State::Aborted);
  EXPECT_EQ(st.code, Code::Stalled);
  EXPECT_TRUE(st.terminal);
  EXPECT_NE(st.message.find("stalled"), std::string::npos);
}

TEST(Stall, ProgressOrAnOpenGateKeepsTheGoalRunning)
{
  BridgeConfig cfg = gatedConfig(100.0);
  cfg.gate.stall_timeout = 5.0;
  TrajectoryExecution ex(cfg);
  std::string msg;
  Tolerances tol;
  tol.goal_time = 1.0;
  const JointTrajectory tr = makeTrajectory();
  ASSERT_EQ(ex.start(tr, tol, 0.0, msg), Code::None);
  VectorXd q = tr.points[0].positions;
  // closed gate, but the error keeps falling by more than the progress threshold every second
  double e = 0.9;
  for (double now = 0.5; now < 12.0; now += 0.5) {
    e -= 0.01;
    const TrackingError t{e, 0.0};
    ASSERT_EQ(ex.update(now, &q, &t).state, State::Running) << now;
  }
  // the gate reopens: the stall clock restarts
  const TrackingError ok{0.0, 0.0};
  ASSERT_EQ(ex.update(12.5, &q, &ok).state, State::Running);
  const TrackingError bad{0.5, 0.0};
  ASSERT_EQ(ex.update(14.0, &q, &bad).state, State::Running);
  EXPECT_EQ(ex.update(18.0, &q, &bad).state, State::Running);   // 4 s closed
  EXPECT_EQ(ex.update(19.5, &q, &bad).code, Code::Stalled);     // 5.5 s closed
}

TEST(Stall, NotAppliedDuringAContactPhaseAndRestartsAfterIt)
{
  BridgeConfig cfg = gatedConfig(1000.0);
  cfg.gate.stall_timeout = 5.0;
  TrajectoryExecution ex(cfg);
  std::string msg;
  Tolerances tol;
  tol.goal_time = 1.0;
  const JointTrajectory tr = makeTrajectory();
  ASSERT_EQ(ex.start(tr, tol, 0.0, msg), Code::None);
  VectorXd q = tr.points[0].positions;
  const TrackingError bad{0.5, 0.0};
  // a force-limited stroke stays behind the reference for much longer than the timeout: no abort
  for (double now = 1.0; now <= 60.0; now += 1.0) {
    ASSERT_EQ(ex.update(now, &q, &bad, true).state, State::Running) << now;
  }
  // the phase ends: the stall timer starts then, not at the start of the stroke
  ASSERT_EQ(ex.update(61.0, &q, &bad, false).state, State::Running);
  EXPECT_EQ(ex.update(65.0, &q, &bad, false).state, State::Running);
  EXPECT_EQ(ex.update(66.5, &q, &bad, false).code, Code::Stalled);
}

TEST(Stall, OffWithoutTimeoutOrWithoutTracking)
{
  BridgeConfig cfg = gatedConfig(1000.0);
  cfg.gate.stall_timeout = 0.0;
  TrajectoryExecution ex(cfg);
  std::string msg;
  Tolerances tol;
  tol.goal_time = 1.0;
  const JointTrajectory tr = makeTrajectory();
  ASSERT_EQ(ex.start(tr, tol, 0.0, msg), Code::None);
  VectorXd q = tr.points[0].positions;
  const TrackingError bad{0.5, 0.0};
  for (double now = 1.0; now < 100.0; now += 1.0) {
    ASSERT_EQ(ex.update(now, &q, &bad).state, State::Running);
  }
  cfg.gate.stall_timeout = 0.5;
  TrajectoryExecution ex2(cfg);
  ASSERT_EQ(ex2.start(tr, tol, 0.0, msg), Code::None);
  for (double now = 0.1; now < 1.9; now += 0.1) {   // the 2 s trajectory is still running, ungated
    ASSERT_EQ(ex2.update(now, &q, nullptr).state, State::Running);
  }
}

TEST(Gate, StaleDiagnosticsMeansNoGating)
{
  TrajectoryExecution ex(gatedConfig());
  std::string msg;
  ASSERT_EQ(ex.start(makeTrajectory(), Tolerances{}, 0.0, msg), Code::None);
  const TrackingError bad{0.5, 0.0};
  Step st;
  for (int i = 1; i <= 50; ++i) {st = ex.update(0.01 * i, nullptr, &bad);}
  EXPECT_DOUBLE_EQ(st.time, 0.0);
  for (int i = 51; i <= 100; ++i) {st = ex.update(0.01 * i, nullptr, nullptr);}   // the message went stale
  EXPECT_NEAR(st.time, 0.5, 1e-9);
  EXPECT_DOUBLE_EQ(ex.rate(), 1.0);
}

TEST(Gate, DisabledGateIgnoresTheError)
{
  BridgeConfig cfg = gatedConfig();
  cfg.gate.enabled = false;
  TrajectoryExecution ex(cfg);
  std::string msg;
  ASSERT_EQ(ex.start(makeTrajectory(), Tolerances{}, 0.0, msg), Code::None);
  const TrackingError bad{0.5, 0.5};
  Step st;
  for (int i = 1; i <= 100; ++i) {st = ex.update(0.01 * i, nullptr, &bad);}
  EXPECT_NEAR(st.time, 1.0, 1e-9);
}
