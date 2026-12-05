#include "trajectory_reference_bridge/bridge_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "diff_ik_core/pose_error.hpp"

namespace trajectory_reference_bridge
{

std::string TrajectorySampler::set(const JointTrajectory & traj, const std::vector<std::string> & joints)
{
  points_.clear();
  duration_ = 0.0;
  const size_t n = joints.size();
  if (traj.joint_names.size() != n) {
    return "joint names do not match the configured joints";
  }
  std::vector<size_t> index(n);   // configured joint i is column index[i] of the goal
  for (size_t i = 0; i < n; ++i) {
    const auto it = std::find(traj.joint_names.begin(), traj.joint_names.end(), joints[i]);
    if (it == traj.joint_names.end()) {
      return "joint " + joints[i] + " is missing from the goal";
    }
    index[i] = static_cast<size_t>(it - traj.joint_names.begin());
  }
  if (traj.points.empty()) {
    return "empty trajectory";
  }
  double prev = -1.0;
  for (const auto & p : traj.points) {
    if (static_cast<size_t>(p.positions.size()) != n ||
      (p.velocities.size() != 0 && static_cast<size_t>(p.velocities.size()) != n))
    {
      return "a point has the wrong number of positions or velocities";
    }
    if (!std::isfinite(p.time_from_start) || p.time_from_start < 0.0 || p.time_from_start <= prev) {
      return "time_from_start must be finite, not negative and increasing";
    }
    if (!p.positions.allFinite() || (p.velocities.size() != 0 && !p.velocities.allFinite())) {
      return "a point is not finite";
    }
    prev = p.time_from_start;
    TrajectoryPoint r;
    r.time_from_start = p.time_from_start;
    r.positions.resize(static_cast<Eigen::Index>(n));
    if (p.velocities.size() != 0) {r.velocities.resize(static_cast<Eigen::Index>(n));}
    for (size_t i = 0; i < n; ++i) {
      r.positions(static_cast<Eigen::Index>(i)) = p.positions(static_cast<Eigen::Index>(index[i]));
      if (p.velocities.size() != 0) {
        r.velocities(static_cast<Eigen::Index>(i)) = p.velocities(static_cast<Eigen::Index>(index[i]));
      }
    }
    points_.push_back(std::move(r));
  }
  duration_ = points_.back().time_from_start;
  return "";
}

void TrajectorySampler::sample(double t, Eigen::VectorXd & q, Eigen::VectorXd & qd) const
{
  const auto & first = points_.front();
  const auto & last = points_.back();
  if (t <= first.time_from_start || points_.size() == 1) {
    q = first.positions;
    qd = Eigen::VectorXd::Zero(q.size());
    if (t >= last.time_from_start) {q = last.positions;}
    return;
  }
  if (t >= last.time_from_start) {
    q = last.positions;
    qd = Eigen::VectorXd::Zero(q.size());
    return;
  }
  size_t k = 1;
  while (points_[k].time_from_start < t) {++k;}
  const auto & a = points_[k - 1];
  const auto & b = points_[k];
  const double h = b.time_from_start - a.time_from_start;
  const double s = (t - a.time_from_start) / h;
  if (a.velocities.size() != 0 && b.velocities.size() != 0) {
    const double s2 = s * s, s3 = s2 * s;
    const double h00 = 2 * s3 - 3 * s2 + 1, h10 = s3 - 2 * s2 + s, h01 = -2 * s3 + 3 * s2, h11 = s3 - s2;
    q = h00 * a.positions + h10 * h * a.velocities + h01 * b.positions + h11 * h * b.velocities;
    const double d00 = 6 * s2 - 6 * s, d10 = 3 * s2 - 4 * s + 1, d01 = -6 * s2 + 6 * s, d11 = 3 * s2 - 2 * s;
    qd = (d00 * a.positions + d01 * b.positions) / h + d10 * a.velocities + d11 * b.velocities;
  } else {
    q = a.positions + s * (b.positions - a.positions);
    qd = (b.positions - a.positions) / h;
  }
}

TrajectoryExecution::TrajectoryExecution(BridgeConfig cfg)
: cfg_(std::move(cfg)) {}

bool TrajectoryExecution::toolPose(const Eigen::VectorXd & q, Eigen::Isometry3d & pose) const
{
  Eigen::Isometry3d flange;
  if (!cfg_.fk || !cfg_.fk(q, flange)) {return false;}
  pose = diff_ik_core::toolPoseFromFlange(flange, cfg_.tool);
  return true;
}

Code TrajectoryExecution::start(
  const JointTrajectory & traj, const Tolerances & tol, double now, std::string & message)
{
  state_ = State::Idle;
  message.clear();
  const std::string err = sampler_.set(traj, cfg_.joints);
  if (!err.empty()) {
    message = err;
    return err.rfind("joint", 0) == 0 ? Code::InvalidJoints : Code::InvalidGoal;
  }
  tol_ = tol;
  const size_t n = cfg_.joints.size();
  if ((!tol_.joint_goal.empty() && tol_.joint_goal.size() != n) ||
    (!tol_.joint_path.empty() && tol_.joint_path.size() != n))
  {
    message = "joint tolerances must have one entry per configured joint";
    return Code::InvalidGoal;
  }
  Eigen::VectorXd q, qd;
  Eigen::Isometry3d pose;
  sampler_.sample(0.0, q, qd);
  if (!toolPose(q, pose)) {
    message = "forward kinematics failed at the first point";
    return Code::InvalidGoal;
  }
  t0_ = now;
  tau_ = 0.0;
  last_now_ = now;
  t_end_ = 0.0;
  ended_ = false;
  rate_ = 1.0;
  closed_ = false;
  state_ = State::Running;
  return Code::None;
}

Step TrajectoryExecution::finish(
  State s, Code c, const std::string & msg, const Eigen::VectorXd * q_meas, const Reference * last)
{
  Step st;
  st.state = s;
  st.code = c;
  st.message = msg;
  st.terminal = true;
  state_ = s;
  if (last) {
    st.reference = *last;
    st.reference.twist.setZero();
    st.has_reference = true;
  } else if (q_meas && toolPose(*q_meas, st.reference.pose)) {
    st.has_reference = true;   // hold where the tool is; the twist stays zero
  }
  return st;
}

Step TrajectoryExecution::cancel(const Eigen::VectorXd * q_meas)
{
  if (state_ != State::Running) {
    Step st;
    st.state = state_;
    return st;
  }
  return finish(State::Canceled, Code::None, "canceled", q_meas, nullptr);
}

double TrajectoryExecution::gateRate(const GateConfig & g, const TrackingError & e)
{
  if (!g.enabled || !std::isfinite(e.position) || !std::isfinite(e.orientation)) {return 1.0;}
  const double err = std::max(std::abs(e.position), std::abs(e.orientation));
  if (err <= g.error_low) {return 1.0;}
  if (err >= g.error_high || g.error_high <= g.error_low) {return 0.0;}
  return 1.0 - (err - g.error_low) / (g.error_high - g.error_low);
}

Step TrajectoryExecution::update(
  double now, const Eigen::VectorXd * q_meas, const TrackingError * tracking, bool contact_phase)
{
  if (state_ != State::Running) {
    Step st;
    st.state = state_;
    return st;
  }
  const double T = sampler_.duration();
  const double dt = std::max(0.0, now - last_now_);   // the clock never runs backwards
  last_now_ = std::max(last_now_, now);
  rate_ = tracking ? gateRate(cfg_.gate, *tracking) : 1.0;
  if (!ended_) {
    const double next = tau_ + rate_ * dt;
    if (next >= T) {
      ended_ = true;
      // wall time at which the clock reached the end (inside this step)
      t_end_ = rate_ > 0.0 ? last_now_ - dt + (T - tau_) / rate_ : last_now_;
      tau_ = T;
    } else {
      tau_ = next;
    }
  }
  // Time since the start for the checks below: the trajectory clock while it runs, T plus the wall time since it
  // reached the end afterwards.
  const double t = ended_ ? T + std::max(0.0, now - t_end_) : tau_;
  const double tc = std::clamp(t, 0.0, T);

  if (cfg_.gate.max_goal_wall_time_factor > 0.0 &&
    now - t0_ > cfg_.gate.max_goal_wall_time_factor * (T + tol_.goal_time))
  {
    return finish(State::Aborted, Code::GoalToleranceViolated,
             "goal not reached within the wall time cap (the arm did not keep up with the trajectory)",
             q_meas, nullptr);
  }

  // No-progress abort: the gate is closed (the arm is too far from the reference) and the error is not shrinking.
  if (tracking && !contact_phase && cfg_.gate.enabled && cfg_.gate.stall_timeout > 0.0 && !ended_ &&
    rate_ <= cfg_.gate.stall_rate)
  {
    const double err = tracking->position + tracking->orientation;
    if (!closed_) {
      closed_ = true;
      closed_since_ = best_time_ = now;
      best_error_ = err;
    } else if (err < best_error_ - cfg_.gate.stall_min_progress) {
      best_error_ = err;
      best_time_ = now;
    }
    if (now - best_time_ > cfg_.gate.stall_timeout) {
      char buf[200];
      std::snprintf(
        buf, sizeof(buf),
        "arm stalled: tracking error %.3f m / %.3f rad not decreasing for %.0f s with the gate closed (trajectory "
        "clock %.1f of %.1f s)", tracking->position, tracking->orientation, now - best_time_, tau_, T);
      return finish(State::Aborted, Code::Stalled, buf, q_meas, nullptr);
    }
  } else {
    closed_ = false;
  }

  Step st;
  st.state = State::Running;
  st.time = t;
  Eigen::VectorXd qd;
  sampler_.sample(tc, st.desired, qd);

  Reference ref;
  if (!toolPose(st.desired, ref.pose)) {
    return finish(State::Aborted, Code::InvalidGoal, "forward kinematics failed", q_meas, nullptr);
  }
  // Twist: derivative of the pose in time from forward kinematics at nearby times, second order: central inside the
  // trajectory, one-sided (three points) within a step of either end; first order if the trajectory is that short.
  if (t < T) {
    const double h = cfg_.twist_dt;
    const auto rel = [&](double s, diff_ik_core::Vector6d & d) {
        Eigen::VectorXd qs, tmp;
        Eigen::Isometry3d ps;
        sampler_.sample(std::clamp(tc + s, 0.0, T), qs, tmp);
        if (!toolPose(qs, ps)) {return false;}
        d.head<3>() = ps.translation() - ref.pose.translation();
        d.tail<3>() = diff_ik_core::rotationLog(ps.linear() * ref.pose.linear().transpose());
        return true;
      };
    diff_ik_core::Vector6d d1, d2;
    if (tc - h >= 0.0 && tc + h <= T) {
      if (rel(h, d1) && rel(-h, d2)) {ref.twist = (d1 - d2) / (2.0 * h);}
    } else if (tc + 2.0 * h <= T) {
      if (rel(h, d1) && rel(2.0 * h, d2)) {ref.twist = (4.0 * d1 - d2) / (2.0 * h);}
    } else if (tc - 2.0 * h >= 0.0) {
      if (rel(-h, d1) && rel(-2.0 * h, d2)) {ref.twist = (d2 - 4.0 * d1) / (2.0 * h);}
    } else if (T > 1e-9) {
      const double s = tc + h <= T ? h : -std::min(h, tc);
      if (std::abs(s) > 1e-9 && rel(s, d1)) {ref.twist = d1 / s;}
    }
  }
  ref.twist *= rate_;   // the clock runs at rate_ times real time, so the feedforward does too
  st.reference = ref;
  st.has_reference = true;

  const bool have_q = q_meas && static_cast<size_t>(q_meas->size()) == cfg_.joints.size() && q_meas->allFinite();
  Eigen::Isometry3d meas;
  bool have_pose = false;
  if (have_q) {
    st.actual = *q_meas;
    st.error = st.desired - *q_meas;
    have_pose = toolPose(*q_meas, meas);
    if (have_pose) {
      const diff_ik_core::Vector6d e = diff_ik_core::poseError(meas, ref.pose);
      st.position_error = e.head<3>().norm();
      st.orientation_error = e.tail<3>().norm();
    }
  }

  const auto joint_exceeds = [&](const std::vector<double> & lim) {
      if (lim.empty() || !have_q) {return false;}
      for (size_t i = 0; i < lim.size(); ++i) {
        if (lim[i] > 0.0 && std::abs(st.error(static_cast<Eigen::Index>(i))) > lim[i]) {return true;}
      }
      return false;
    };

  if (t < T) {
    if (have_pose && ((tol_.path_position > 0.0 && st.position_error > tol_.path_position) ||
      (tol_.path_orientation > 0.0 && st.orientation_error > tol_.path_orientation)) )
    {
      return finish(State::Aborted, Code::PathToleranceViolated, "path tolerance violated (contact pose)",
               q_meas, nullptr);
    }
    if (joint_exceeds(tol_.joint_path)) {
      return finish(State::Aborted, Code::PathToleranceViolated, "path tolerance violated (joint)", q_meas, nullptr);
    }
    return st;
  }

  // At or past the end: the reference is the last point, the goal ends within tolerance or when the time is used up.
  const bool within = have_pose && st.position_error <= tol_.goal_position &&
    st.orientation_error <= tol_.goal_orientation && !joint_exceeds(tol_.joint_goal);
  if (within) {
    return finish(State::Succeeded, Code::None, "goal reached", q_meas, &ref);
  }
  if (t > T + tol_.goal_time) {
    return finish(State::Aborted, Code::GoalToleranceViolated,
             have_pose ? "goal tolerance not reached in the goal time" : "no joint state to check the goal",
             q_meas, nullptr);
  }
  return st;
}

}  // namespace trajectory_reference_bridge
