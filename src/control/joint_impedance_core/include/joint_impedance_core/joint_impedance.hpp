#pragma once

#include <Eigen/Dense>
#include <cstddef>
#include <stdexcept>

namespace joint_impedance_core {

// Joint-space impedance law, written from the published equation
//
//   tau = -Kp (q - q_des) - Kd (qd - qd_des) + bias
//
// with diagonal Kp and Kd. `bias` is whatever the caller supplies as gravity (and optionally Coriolis)
// compensation: gravity_core::GravityModel::compute, MuJoCo's mj_rne, or the hardware's own estimate.
// No ROS, no allocation in step() once the object is built and the first call has sized the scratch space.

struct Params {
  Eigen::VectorXd kp;         // N m/rad (N/m), one per joint, >= 0
  Eigen::VectorXd kd;         // N m s/rad, >= 0
  Eigen::VectorXd tau_limit;  // symmetric saturation per joint, > 0 (use the URDF effort limit)

  // Null-space posture term, active only when a Jacobian is passed to step(). Empty vectors disable it.
  Eigen::VectorXd posture_kp;  // >= 0, size n or empty
  Eigen::VectorXd posture_kd;  // >= 0, size n or empty
  Eigen::VectorXd q_posture;   // preferred configuration, size n or empty
  double projector_damping = 1e-4;  // lambda in (J A J^T + lambda^2 I)^-1

  // Engagement: Kp, Kd and the posture gains are scaled by smoothstep(t / ramp_time) after engage().
  double ramp_time = 1.0;     // s, 0 = no ramp
  bool ramp_bias = false;     // false: the bias is applied in full from the first step (arm floats, no drop)

  // Output slew limit, N m/s per joint. 0 disables it.
  double tau_rate_limit = 0.0;
};

enum class Status { Ok, Saturated, InvalidInput };

struct Input {
  const Eigen::VectorXd* q = nullptr;
  const Eigen::VectorXd* qd = nullptr;
  const Eigen::VectorXd* bias = nullptr;      // optional: nullptr means no bias (a PD-only law)
  const Eigen::MatrixXd* jacobian = nullptr;  // optional, m x n, enables the null-space posture term
  const Eigen::MatrixXd* inertia = nullptr;   // optional, n x n joint-space inertia: dynamically consistent projector
};

// Stateless law, exposed for testing and for callers that do their own ramping.
void impedanceTorque(const Eigen::VectorXd& kp, const Eigen::VectorXd& kd, const Eigen::VectorXd& q,
                     const Eigen::VectorXd& qd, const Eigen::VectorXd& q_des, const Eigen::VectorXd& qd_des,
                     Eigen::VectorXd& tau);

// Transpose of the null-space projector, applied to joint torques: N^T = I - J^T L J A^-1 with
// L = (J A^-1 J^T + lambda^2 I)^-1 when `inertia` (A) is given (dynamically consistent), and
// N^T = I - J^T (J J^T + lambda^2 I)^-1 J otherwise (Euclidean). A torque N^T tau produces no task-space force.
Eigen::MatrixXd nullSpaceProjectorT(const Eigen::MatrixXd& jacobian, const Eigen::MatrixXd* inertia, double damping);

double smoothstep(double x);  // 3x^2 - 2x^3 clamped to [0, 1]

class JointImpedance {
 public:
  // Throws std::invalid_argument for size mismatches, negative gains or non-positive limits.
  explicit JointImpedance(Params p);

  size_t dof() const { return static_cast<size_t>(p_.kp.size()); }
  const Params& params() const { return p_; }

  // Start (or restart) from the measured state: the desired position becomes q so the first torque is the
  // bias alone, the gain ramp restarts at zero. `tau_initial` (optional, size n) seeds the slew limiter, for
  // example with the torque the hardware is already holding.
  void engage(const Eigen::VectorXd& q, const Eigen::VectorXd* tau_initial = nullptr);
  bool engaged() const { return engaged_; }

  // Move the desired position to q_goal along a minimum-jerk path of `duration` seconds (0 = jump). The
  // desired velocity feeds the damping term.
  void setTarget(const Eigen::VectorXd& q_goal, double duration);

  // One control step. Not engaged or non-finite input: tau = 0 and InvalidInput (the caller should hold).
  Status step(const Input& in, double dt, Eigen::VectorXd& tau);

  const Eigen::VectorXd& desiredPosition() const { return q_des_; }
  const Eigen::VectorXd& desiredVelocity() const { return qd_des_; }
  double gainScale() const { return gain_scale_; }
  bool targetReached() const { return !moving_; }

 private:
  Params p_;
  bool engaged_ = false;
  double t_engaged_ = 0.0;
  double gain_scale_ = 0.0;
  bool moving_ = false;
  double move_t_ = 0.0, move_T_ = 0.0;
  Eigen::VectorXd q_from_, q_goal_, q_des_, qd_des_;
  Eigen::VectorXd tau_prev_, tau_pd_, tau_post_, scratch_;
  bool have_prev_ = false;
};

}  // namespace joint_impedance_core
