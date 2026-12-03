#include "joint_impedance_core/joint_impedance.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace joint_impedance_core {

namespace {

bool finite(const Eigen::VectorXd& v) { return v.allFinite(); }

void requireSize(const Eigen::VectorXd& v, Eigen::Index n, const char* name, bool allow_empty) {
  if (v.size() == n || (allow_empty && v.size() == 0)) return;
  throw std::invalid_argument(std::string("joint_impedance_core: size mismatch in ") + name);
}

}  // namespace

double smoothstep(double x) {
  x = std::min(1.0, std::max(0.0, x));
  return x * x * (3.0 - 2.0 * x);
}

void impedanceTorque(const Eigen::VectorXd& kp, const Eigen::VectorXd& kd, const Eigen::VectorXd& q,
                     const Eigen::VectorXd& qd, const Eigen::VectorXd& q_des, const Eigen::VectorXd& qd_des,
                     Eigen::VectorXd& tau) {
  tau.resize(q.size());
  tau.array() = -kp.array() * (q - q_des).array() - kd.array() * (qd - qd_des).array();
}

Eigen::MatrixXd nullSpaceProjectorT(const Eigen::MatrixXd& jac, const Eigen::MatrixXd* inertia, double damping) {
  const Eigen::Index n = jac.cols(), m = jac.rows();
  const Eigen::MatrixXd eye_m = Eigen::MatrixXd::Identity(m, m);
  const double l2 = damping * damping;
  if (inertia != nullptr) {
    // J A^-1 via a solve, no explicit inverse.
    const Eigen::MatrixXd a_inv_jt = inertia->ldlt().solve(jac.transpose());  // n x m
    const Eigen::MatrixXd lambda = (jac * a_inv_jt + l2 * eye_m).ldlt().solve(eye_m);
    // N^T = I - J^T L J A^-1 = I - J^T L (A^-1 J^T)^T  (A symmetric)
    return Eigen::MatrixXd::Identity(n, n) - jac.transpose() * lambda * a_inv_jt.transpose();
  }
  const Eigen::MatrixXd g = (jac * jac.transpose() + l2 * eye_m).ldlt().solve(jac);
  return Eigen::MatrixXd::Identity(n, n) - jac.transpose() * g;
}

JointImpedance::JointImpedance(Params p) : p_(std::move(p)) {
  const Eigen::Index n = p_.kp.size();
  if (n == 0) throw std::invalid_argument("joint_impedance_core: no joints");
  requireSize(p_.kd, n, "kd", false);
  requireSize(p_.tau_limit, n, "tau_limit", false);
  requireSize(p_.posture_kp, n, "posture_kp", true);
  requireSize(p_.posture_kd, n, "posture_kd", true);
  requireSize(p_.q_posture, n, "q_posture", true);
  if (!finite(p_.kp) || !finite(p_.kd) || !finite(p_.tau_limit) || !finite(p_.posture_kp) ||
      !finite(p_.posture_kd) || !finite(p_.q_posture)) {
    throw std::invalid_argument("joint_impedance_core: non-finite parameter");
  }
  if ((p_.kp.array() < 0).any() || (p_.kd.array() < 0).any() || (p_.posture_kp.array() < 0).any() ||
      (p_.posture_kd.array() < 0).any()) {
    throw std::invalid_argument("joint_impedance_core: negative gain");
  }
  if ((p_.tau_limit.array() <= 0).any()) throw std::invalid_argument("joint_impedance_core: tau_limit must be > 0");
  if (p_.ramp_time < 0 || p_.tau_rate_limit < 0 || p_.projector_damping < 0 || !std::isfinite(p_.ramp_time) ||
      !std::isfinite(p_.tau_rate_limit) || !std::isfinite(p_.projector_damping)) {
    throw std::invalid_argument("joint_impedance_core: bad ramp, rate or damping");
  }
  q_des_ = q_from_ = q_goal_ = Eigen::VectorXd::Zero(n);
  qd_des_ = tau_prev_ = tau_pd_ = tau_post_ = scratch_ = Eigen::VectorXd::Zero(n);
}

void JointImpedance::engage(const Eigen::VectorXd& q, const Eigen::VectorXd* tau_initial) {
  if (q.size() != q_des_.size() || !q.allFinite()) {
    throw std::invalid_argument("joint_impedance_core: engage needs a finite q of the right size");
  }
  if (tau_initial != nullptr && (tau_initial->size() != q.size() || !tau_initial->allFinite())) {
    throw std::invalid_argument("joint_impedance_core: engage tau_initial must be finite and sized n");
  }
  q_des_ = q_from_ = q_goal_ = q;
  qd_des_.setZero();
  moving_ = false;
  engaged_ = true;
  t_engaged_ = 0.0;
  gain_scale_ = p_.ramp_time > 0 ? 0.0 : 1.0;
  have_prev_ = tau_initial != nullptr;
  if (have_prev_) tau_prev_ = *tau_initial;
}

void JointImpedance::setTarget(const Eigen::VectorXd& q_goal, double duration) {
  if (!engaged_) throw std::logic_error("joint_impedance_core: setTarget before engage");
  if (q_goal.size() != q_des_.size() || !q_goal.allFinite() || !std::isfinite(duration) || duration < 0) {
    throw std::invalid_argument("joint_impedance_core: bad target");
  }
  q_from_ = q_des_;
  q_goal_ = q_goal;
  if (duration <= 0) {
    q_des_ = q_goal;
    qd_des_.setZero();
    moving_ = false;
    return;
  }
  move_t_ = 0.0;
  move_T_ = duration;
  moving_ = true;
}

Status JointImpedance::step(const Input& in, double dt, Eigen::VectorXd& tau) {
  const Eigen::Index n = q_des_.size();
  tau = Eigen::VectorXd::Zero(n);
  if (!engaged_ || in.q == nullptr || in.qd == nullptr || in.q->size() != n || in.qd->size() != n ||
      !in.q->allFinite() || !in.qd->allFinite() || !std::isfinite(dt) || dt <= 0) {
    return Status::InvalidInput;
  }
  if (in.bias != nullptr && (in.bias->size() != n || !in.bias->allFinite())) return Status::InvalidInput;
  if (in.jacobian != nullptr && (in.jacobian->cols() != n || in.jacobian->rows() == 0 || !in.jacobian->allFinite())) {
    return Status::InvalidInput;
  }
  if (in.inertia != nullptr && (in.inertia->rows() != n || in.inertia->cols() != n || !in.inertia->allFinite())) {
    return Status::InvalidInput;
  }

  // Desired trajectory (minimum jerk) and the gain ramp.
  if (moving_) {
    move_t_ += dt;
    const double u = std::min(1.0, move_t_ / move_T_);
    const double s = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
    const double ds = u >= 1.0 ? 0.0 : 30.0 * u * u * (1.0 - u) * (1.0 - u) / move_T_;
    q_des_ = q_from_ + s * (q_goal_ - q_from_);
    qd_des_ = ds * (q_goal_ - q_from_);
    if (u >= 1.0) {
      moving_ = false;
      q_des_ = q_goal_;
      qd_des_.setZero();
    }
  }
  t_engaged_ += dt;
  gain_scale_ = p_.ramp_time > 0 ? smoothstep(t_engaged_ / p_.ramp_time) : 1.0;

  impedanceTorque(p_.kp, p_.kd, *in.q, *in.qd, q_des_, qd_des_, tau_pd_);
  tau = gain_scale_ * tau_pd_;

  if (in.jacobian != nullptr && p_.posture_kp.size() == n && p_.q_posture.size() == n) {
    scratch_.setZero();  // posture velocity target is zero
    impedanceTorque(p_.posture_kp, p_.posture_kd.size() == n ? p_.posture_kd : Eigen::VectorXd::Zero(n), *in.q,
                    *in.qd, p_.q_posture, scratch_, tau_post_);
    tau += gain_scale_ * (nullSpaceProjectorT(*in.jacobian, in.inertia, p_.projector_damping) * tau_post_);
  }

  if (in.bias != nullptr) tau += (p_.ramp_bias ? gain_scale_ : 1.0) * *in.bias;

  Status status = Status::Ok;
  for (Eigen::Index i = 0; i < n; ++i) {
    const double lim = p_.tau_limit[i];
    if (tau[i] > lim) { tau[i] = lim; status = Status::Saturated; }
    if (tau[i] < -lim) { tau[i] = -lim; status = Status::Saturated; }
  }
  if (p_.tau_rate_limit > 0 && have_prev_) {
    const double step_max = p_.tau_rate_limit * dt;
    tau = tau.array().max(tau_prev_.array() - step_max).min(tau_prev_.array() + step_max);
  }
  tau_prev_ = tau;
  have_prev_ = true;
  return status;
}

}  // namespace joint_impedance_core
