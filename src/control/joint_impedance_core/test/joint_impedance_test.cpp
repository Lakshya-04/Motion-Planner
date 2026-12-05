#include <gtest/gtest.h>

#include <cmath>

#include "joint_impedance_core/joint_impedance.hpp"

using joint_impedance_core::Input;
using joint_impedance_core::JointImpedance;
using joint_impedance_core::Params;
using joint_impedance_core::Status;
using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace {

Params makeParams(int n, double kp = 100.0, double kd = 10.0, double lim = 50.0) {
  Params p;
  p.kp = VectorXd::Constant(n, kp);
  p.kd = VectorXd::Constant(n, kd);
  p.tau_limit = VectorXd::Constant(n, lim);
  p.ramp_time = 0.0;
  return p;
}

}  // namespace

TEST(JointImpedance, LawMatchesEquationByHand) {
  VectorXd kp(2), kd(2), q(2), qd(2), qdes(2), qddes(2), tau;
  kp << 100, 50;
  kd << 10, 5;
  q << 0.3, -0.2;
  qd << 0.1, 0.4;
  qdes << 0.1, 0.1;
  qddes << 0.0, 0.2;
  joint_impedance_core::impedanceTorque(kp, kd, q, qd, qdes, qddes, tau);
  EXPECT_NEAR(tau[0], -100 * 0.2 - 10 * 0.1, 1e-12);
  EXPECT_NEAR(tau[1], -50 * (-0.3) - 5 * 0.2, 1e-12);
}

TEST(JointImpedance, EngageGivesBiasOnlyAtFirstStep) {
  JointImpedance c(makeParams(3));
  VectorXd q(3), qd = VectorXd::Zero(3), bias(3), tau;
  q << 0.5, -1.0, 2.0;
  bias << 3.0, -4.0, 5.0;
  c.engage(q);
  Input in;
  in.q = &q; in.qd = &qd; in.bias = &bias;
  EXPECT_EQ(c.step(in, 0.001, tau), Status::Ok);
  EXPECT_NEAR((tau - bias).norm(), 0.0, 1e-12);
}

TEST(JointImpedance, NoBiasMeansPurePd) {
  JointImpedance c(makeParams(1));
  VectorXd q(1), qd(1), tau;
  q << 0.0; qd << 0.0;
  c.engage(q);
  q << 0.1;
  Input in;
  in.q = &q; in.qd = &qd;
  c.step(in, 0.001, tau);
  EXPECT_NEAR(tau[0], -10.0, 1e-12);
}

TEST(JointImpedance, SaturatesAndReports) {
  JointImpedance c(makeParams(2, 1000.0, 0.0, 20.0));
  VectorXd q = VectorXd::Zero(2), qd = VectorXd::Zero(2), tau;
  c.engage(q);
  q << 1.0, -1.0;
  Input in;
  in.q = &q; in.qd = &qd;
  EXPECT_EQ(c.step(in, 0.001, tau), Status::Saturated);
  EXPECT_DOUBLE_EQ(tau[0], -20.0);
  EXPECT_DOUBLE_EQ(tau[1], 20.0);
}

TEST(JointImpedance, SaturationAppliesToBiasToo) {
  JointImpedance c(makeParams(1, 0.0, 0.0, 10.0));
  VectorXd q = VectorXd::Zero(1), qd = VectorXd::Zero(1), bias(1), tau;
  bias << 30.0;
  c.engage(q);
  Input in;
  in.q = &q; in.qd = &qd; in.bias = &bias;
  c.step(in, 0.001, tau);
  EXPECT_DOUBLE_EQ(tau[0], 10.0);
}

TEST(JointImpedance, GainRampIsMonotoneAndStartsAtZero) {
  Params p = makeParams(1);
  p.ramp_time = 1.0;
  JointImpedance c(p);
  VectorXd q = VectorXd::Zero(1), qd = VectorXd::Zero(1), tau;
  c.engage(q);
  q << 0.1;  // a constant 0.1 rad error
  Input in;
  in.q = &q; in.qd = &qd;
  double prev = 0.0;
  c.step(in, 0.001, tau);
  EXPECT_LT(std::abs(tau[0]), 1e-3);  // practically no torque right after engagement
  for (int i = 0; i < 1100; ++i) {
    c.step(in, 0.001, tau);
    EXPECT_GE(std::abs(tau[0]) + 1e-12, prev);
    prev = std::abs(tau[0]);
  }
  EXPECT_NEAR(tau[0], -10.0, 1e-9);  // full gain after ramp_time
  EXPECT_DOUBLE_EQ(c.gainScale(), 1.0);
}

TEST(JointImpedance, RampBiasOptionScalesBias) {
  Params p = makeParams(1, 0.0, 0.0);
  p.ramp_time = 1.0;
  p.ramp_bias = true;
  JointImpedance c(p);
  VectorXd q = VectorXd::Zero(1), qd = VectorXd::Zero(1), bias(1), tau;
  bias << 10.0;
  c.engage(q);
  Input in;
  in.q = &q; in.qd = &qd; in.bias = &bias;
  for (int i = 0; i < 500; ++i) c.step(in, 0.001, tau);
  EXPECT_NEAR(tau[0], 5.0, 0.05);  // smoothstep(0.5) = 0.5
}

TEST(JointImpedance, MinimumJerkTargetReachesGoalWithZeroEndVelocity) {
  JointImpedance c(makeParams(2));
  VectorXd q = VectorXd::Zero(2), qd = VectorXd::Zero(2), tau, goal(2);
  goal << 1.0, -0.5;
  c.engage(q);
  c.setTarget(goal, 1.0);
  Input in;
  in.q = &q; in.qd = &qd;
  for (int i = 0; i < 499; ++i) c.step(in, 0.001, tau);
  EXPECT_FALSE(c.targetReached());
  EXPECT_NEAR(c.desiredPosition()[0], 0.5, 2e-3);  // midpoint of a symmetric profile
  EXPECT_GT(c.desiredVelocity()[0], 1.5);          // peak 1.875 * distance / T
  for (int i = 0; i < 600; ++i) c.step(in, 0.001, tau);
  EXPECT_TRUE(c.targetReached());
  EXPECT_NEAR((c.desiredPosition() - goal).norm(), 0.0, 1e-12);
  EXPECT_DOUBLE_EQ(c.desiredVelocity().norm(), 0.0);
}

TEST(JointImpedance, MovingTargetFeedsDampingWithDesiredVelocity) {
  JointImpedance c(makeParams(1, 0.0, 10.0));
  VectorXd q = VectorXd::Zero(1), qd = VectorXd::Zero(1), tau, goal(1);
  goal << 1.0;
  c.engage(q);
  c.setTarget(goal, 1.0);
  Input in;
  in.q = &q; in.qd = &qd;
  for (int i = 0; i < 500; ++i) c.step(in, 0.001, tau);
  // kd * qd_des with qd = 0: tau = +10 * qd_des
  EXPECT_NEAR(tau[0], 10.0 * c.desiredVelocity()[0], 1e-9);
}

TEST(JointImpedance, SlewLimitBoundsTorqueChange) {
  Params p = makeParams(1, 1000.0, 0.0, 100.0);
  p.tau_rate_limit = 200.0;  // 0.2 N m per 1 ms step
  JointImpedance c(p);
  VectorXd q = VectorXd::Zero(1), qd = VectorXd::Zero(1), tau;
  VectorXd seed = VectorXd::Zero(1);
  c.engage(q, &seed);
  q << -0.05;  // wants +50 N m at once
  Input in;
  in.q = &q; in.qd = &qd;
  double prev = 0.0;
  for (int i = 0; i < 10; ++i) {
    c.step(in, 0.001, tau);
    EXPECT_LE(std::abs(tau[0] - prev), 0.2 + 1e-12);
    prev = tau[0];
  }
  EXPECT_NEAR(tau[0], 2.0, 1e-9);
}

TEST(JointImpedance, InvalidInputGivesZeroTorque) {
  JointImpedance c(makeParams(2));
  VectorXd q = VectorXd::Zero(2), qd = VectorXd::Zero(2), tau;
  Input in;
  in.q = &q; in.qd = &qd;
  EXPECT_EQ(c.step(in, 0.001, tau), Status::InvalidInput);  // not engaged
  c.engage(q);
  q[0] = std::nan("");
  EXPECT_EQ(c.step(in, 0.001, tau), Status::InvalidInput);
  EXPECT_DOUBLE_EQ(tau.norm(), 0.0);
  q[0] = 0.0;
  VectorXd bad_bias = VectorXd::Zero(3);
  in.bias = &bad_bias;
  EXPECT_EQ(c.step(in, 0.001, tau), Status::InvalidInput);
  in.bias = nullptr;
  EXPECT_EQ(c.step(in, 0.0, tau), Status::InvalidInput);
}

TEST(JointImpedance, ConstructorRejectsBadParams) {
  Params p = makeParams(2);
  p.kd = VectorXd::Constant(3, 1.0);
  EXPECT_THROW(JointImpedance{p}, std::invalid_argument);
  p = makeParams(2);
  p.kp[0] = -1.0;
  EXPECT_THROW(JointImpedance{p}, std::invalid_argument);
  p = makeParams(2);
  p.tau_limit[1] = 0.0;
  EXPECT_THROW(JointImpedance{p}, std::invalid_argument);
  p = makeParams(2);
  p.q_posture = VectorXd::Zero(1);
  EXPECT_THROW(JointImpedance{p}, std::invalid_argument);
}

TEST(NullSpace, EuclideanProjectedTorqueDoesNotFeedTheTask) {
  MatrixXd J(2, 4);
  J << 1, 0.5, 0, 0.2,
       0, 1, 0.3, -0.4;
  const MatrixXd Nt = joint_impedance_core::nullSpaceProjectorT(J, nullptr, 0.0);
  VectorXd tau(4);
  tau << 1.0, -2.0, 3.0, 0.5;
  // Task force of a joint torque is F = (J^+)^T tau; J N = 0 is the same statement for the transpose.
  EXPECT_NEAR((J * Nt.transpose()).norm(), 0.0, 1e-9);
  EXPECT_NEAR((Nt * Nt - Nt).norm(), 0.0, 1e-9);  // idempotent
  (void)tau;
}

TEST(NullSpace, DynamicallyConsistentProjectorUsesInertia) {
  MatrixXd J(1, 3);
  J << 1, 1, 0;
  MatrixXd A = MatrixXd::Identity(3, 3);
  A(0, 0) = 4.0; A(0, 1) = A(1, 0) = 0.5; A(2, 2) = 2.0;
  const MatrixXd Nt = joint_impedance_core::nullSpaceProjectorT(J, &A, 0.0);
  const MatrixXd Ainv = A.inverse();
  // Task-space force from a projected torque: (J A^-1 J^T)^-1 J A^-1 N^T tau must vanish.
  EXPECT_NEAR((J * Ainv * Nt).norm(), 0.0, 1e-9);
  EXPECT_NEAR((Nt * Nt - Nt).norm(), 0.0, 1e-9);
  // and it differs from the Euclidean projector for a non-identity inertia
  EXPECT_GT((Nt - joint_impedance_core::nullSpaceProjectorT(J, nullptr, 0.0)).norm(), 1e-3);
}

TEST(JointImpedance, PostureTermActsOnlyInNullSpace) {
  // 3 joints, 1 task row. The posture pull must not change the torque component the task feels.
  Params p = makeParams(3, 0.0, 0.0, 100.0);
  p.posture_kp = VectorXd::Constant(3, 20.0);
  p.posture_kd = VectorXd::Zero(3);
  p.q_posture = VectorXd::Zero(3);
  p.projector_damping = 0.0;
  JointImpedance c(p);
  VectorXd q = VectorXd::Zero(3), qd = VectorXd::Zero(3), tau;
  c.engage(q);
  q << 0.3, -0.2, 0.5;
  MatrixXd J(1, 3);
  J << 1, 0, 1;
  Input in;
  in.q = &q; in.qd = &qd; in.jacobian = &J;
  EXPECT_EQ(c.step(in, 0.001, tau), Status::Ok);
  EXPECT_GT(tau.norm(), 1e-3);                 // the posture term does something
  EXPECT_NEAR((J * tau).value(), 0.0, 1e-9);   // Euclidean: J tau = 0, no force along the task
  // without a Jacobian the posture term is skipped
  in.jacobian = nullptr;
  c.step(in, 0.001, tau);
  EXPECT_DOUBLE_EQ(tau.norm(), 0.0);
}

TEST(JointImpedance, PostureAndBiasCombine) {
  Params p = makeParams(2, 0.0, 0.0, 100.0);
  p.posture_kp = VectorXd::Constant(2, 10.0);
  p.q_posture = VectorXd::Zero(2);
  p.projector_damping = 0.0;
  JointImpedance c(p);
  VectorXd q = VectorXd::Zero(2), qd = VectorXd::Zero(2), bias(2), tau;
  bias << 1.0, 2.0;
  c.engage(q);
  MatrixXd J(1, 2);
  J << 1, 0;  // the null space is joint 2 only
  q << 0.1, 0.2;
  Input in;
  in.q = &q; in.qd = &qd; in.bias = &bias; in.jacobian = &J;
  c.step(in, 0.001, tau);
  EXPECT_NEAR(tau[0], 1.0, 1e-9);
  EXPECT_NEAR(tau[1], 2.0 - 10.0 * 0.2, 1e-9);
}

TEST(JointImpedance, PostureIsOffByDefaultEvenWithAJacobian) {
  Params p = makeParams(2, 0.0, 0.0, 100.0);  // no posture_* set
  JointImpedance c(p);
  VectorXd q = VectorXd::Zero(2), qd = VectorXd::Zero(2), tau;
  c.engage(q);
  q << 0.4, -0.3;
  MatrixXd J(1, 2);
  J << 1, 0;
  Input in;
  in.q = &q; in.qd = &qd; in.jacobian = &J;
  EXPECT_EQ(c.step(in, 0.001, tau), Status::Ok);
  EXPECT_DOUBLE_EQ(tau.norm(), 0.0);
}

TEST(JointImpedance, PostureGainsFollowTheEngagementRamp) {
  Params p = makeParams(2, 0.0, 0.0, 100.0);
  p.posture_kp = VectorXd::Constant(2, 10.0);
  p.q_posture = VectorXd::Zero(2);
  p.projector_damping = 0.0;
  p.ramp_time = 1.0;
  JointImpedance c(p);
  VectorXd q = VectorXd::Zero(2), qd = VectorXd::Zero(2), tau;
  c.engage(q);
  q << 0.1, 0.5;
  MatrixXd J(1, 2);
  J << 1, 0;
  Input in;
  in.q = &q; in.qd = &qd; in.jacobian = &J;
  c.step(in, 0.001, tau);
  EXPECT_NEAR(tau[1], -10.0 * 0.5 * c.gainScale(), 1e-9);
  EXPECT_LT(std::abs(tau[1]), 0.01);  // ramp has barely started
  for (int i = 0; i < 1200; ++i) c.step(in, 0.001, tau);
  EXPECT_NEAR(tau[1], -5.0, 1e-9);    // full gain after the ramp
}

TEST(JointImpedance, PostureDampingActsOnNullSpaceVelocityOnly) {
  Params p = makeParams(2, 0.0, 0.0, 100.0);
  p.posture_kp = VectorXd::Zero(2);
  p.posture_kd = VectorXd::Constant(2, 4.0);
  p.q_posture = VectorXd::Zero(2);
  p.projector_damping = 0.0;
  JointImpedance c(p);
  VectorXd q = VectorXd::Zero(2), qd(2), tau;
  qd << 1.0, 2.0;
  c.engage(q);
  MatrixXd J(1, 2);
  J << 1, 0;
  Input in;
  in.q = &q; in.qd = &qd; in.jacobian = &J;
  c.step(in, 0.001, tau);
  EXPECT_NEAR(tau[0], 0.0, 1e-9);        // the task joint is not damped by the posture term
  EXPECT_NEAR(tau[1], -4.0 * 2.0, 1e-9);
}

TEST(JointImpedance, PostureWithDampedProjectorStaysFiniteAtAZeroJacobian) {
  Params p = makeParams(3, 0.0, 0.0, 100.0);
  p.posture_kp = VectorXd::Constant(3, 10.0);
  p.q_posture = VectorXd::Zero(3);
  JointImpedance c(p);  // default projector_damping
  VectorXd q = VectorXd::Zero(3), qd = VectorXd::Zero(3), tau;
  c.engage(q);
  q << 0.1, 0.2, 0.3;
  MatrixXd J = MatrixXd::Zero(2, 3);  // no task: the whole space is null space
  Input in;
  in.q = &q; in.qd = &qd; in.jacobian = &J;
  EXPECT_EQ(c.step(in, 0.001, tau), Status::Ok);
  EXPECT_TRUE(tau.allFinite());
  EXPECT_NEAR(tau[2], -3.0, 1e-9);
}

TEST(JointImpedance, ConstructorRejectsBadPostureParams) {
  Params p = makeParams(2);
  p.posture_kp = VectorXd::Constant(2, -1.0);
  EXPECT_THROW(JointImpedance{p}, std::invalid_argument);
  p.posture_kp = VectorXd::Constant(3, 1.0);  // wrong size
  EXPECT_THROW(JointImpedance{p}, std::invalid_argument);
  p.posture_kp = VectorXd::Constant(2, 1.0);
  p.projector_damping = -1e-3;
  EXPECT_THROW(JointImpedance{p}, std::invalid_argument);
}

TEST(JointImpedance, ClosedLoopSingleJointSettlesWithoutOvershootWhenCriticallyDamped) {
  // I qdd = tau - g, with gravity feedforward; kp = 100, I = 1, kd = 2 sqrt(kp I) = 20.
  Params p = makeParams(1, 100.0, 20.0, 1000.0);
  JointImpedance c(p);
  VectorXd q = VectorXd::Zero(1), qd = VectorXd::Zero(1), bias(1), tau, goal(1);
  goal << 0.5;
  c.engage(q);
  c.setTarget(goal, 0.0);
  const double g = 9.81, dt = 0.0005;
  double qmax = 0.0;
  for (int i = 0; i < 20000; ++i) {
    bias[0] = g;
    Input in;
    in.q = &q; in.qd = &qd; in.bias = &bias;
    c.step(in, dt, tau);
    const double qdd = tau[0] - g;
    qd[0] += qdd * dt;
    q[0] += qd[0] * dt;
    qmax = std::max(qmax, q[0]);
  }
  EXPECT_NEAR(q[0], 0.5, 1e-4);
  EXPECT_LT(qmax, 0.5 + 1e-3);
}
