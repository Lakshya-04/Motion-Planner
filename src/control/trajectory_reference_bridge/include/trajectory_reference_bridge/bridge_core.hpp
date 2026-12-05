/**
 * @file bridge_core.hpp
 * @brief ROS-free core of trajectory_reference_bridge: a joint trajectory sampled into contact-pose references.
 * @details A FollowJointTrajectory goal becomes a stream of Cartesian references for a diff-IK controller
 *          (cartesian_tracking_controller): the joint trajectory is sampled at the controller rate, each sample goes
 *          through forward kinematics (a callback, so no kinematics library is linked here) and the flange pose is
 *          moved to the contact point with diff_ik_core::toolPoseFromFlange. The twist is a central difference of
 *          that pose in time. The goal's progress is judged like a standard FollowJointTrajectory server: path
 *          tolerance while running, goal tolerance and goal time tolerance after the end, cancel and preempt.
 *          Differences from a standard server, all deliberate: the tolerances are first of all in task space
 *          (contact pose), because the diff-IK controller tracks the pose and the redundant joints (lift plus arm) may
 *          end up away from the trajectory's joint values; per-joint tolerances are only checked when given.
 *          The core has no clock: the caller passes the time.
 * @author Lakshya Agarwal <100lakshyaagarwal@gmail.com>
 */
#pragma once

#include <Eigen/Dense>

#include <functional>
#include <string>
#include <vector>

#include "diff_ik_core/diff_ik.hpp"
#include "diff_ik_core/tool_correction.hpp"

namespace trajectory_reference_bridge
{

struct TrajectoryPoint
{
  double time_from_start = 0.0;   ///< s
  Eigen::VectorXd positions;
  Eigen::VectorXd velocities;     ///< empty: not given
};

struct JointTrajectory
{
  std::vector<std::string> joint_names;
  std::vector<TrajectoryPoint> points;
};

/// Flange pose in the kinematics base frame for joint positions (in the configured joint order); false = failed.
using FlangeFk = std::function<bool (const Eigen::VectorXd &, Eigen::Isometry3d &)>;

/// Samples a validated trajectory: cubic Hermite between two points that both carry velocities, linear otherwise.
/// Before the first point and after the last it holds that point with zero velocity.
class TrajectorySampler
{
public:
  /// Checks and reorders `traj` to `joints`. Returns an empty string if it is usable, else why not.
  std::string set(const JointTrajectory & traj, const std::vector<std::string> & joints);
  double duration() const {return duration_;}
  bool empty() const {return points_.empty();}
  void sample(double t, Eigen::VectorXd & q, Eigen::VectorXd & qd) const;

private:
  std::vector<TrajectoryPoint> points_;
  double duration_ = 0.0;
};

struct Tolerances
{
  double goal_position = 0.01;      ///< m, contact point against the last reference
  double goal_orientation = 0.1;    ///< rad
  double path_position = 0.0;       ///< m while running, <= 0: not checked
  double path_orientation = 0.0;    ///< rad, <= 0: not checked
  double goal_time = 5.0;           ///< s after the trajectory end to reach the goal tolerance
  std::vector<double> joint_goal;   ///< per joint (configured order), empty: not checked; <= 0 entries skipped
  std::vector<double> joint_path;   ///< same, while running
};

struct Reference
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();   ///< contact pose, kinematics base frame
  diff_ik_core::Vector6d twist = diff_ik_core::Vector6d::Zero();   ///< [lin; ang], same frame
};

enum class State { Idle, Running, Succeeded, Aborted, Canceled };

enum class Code
{
  None,
  InvalidJoints,       ///< joint names do not match the configured joints
  InvalidGoal,         ///< empty, non-finite or non-increasing trajectory, kinematics failure
  PathToleranceViolated,
  GoalToleranceViolated,   ///< also: goal time tolerance used up
  Stalled,                 ///< gate closed and no progress for the stall timeout
  Preempted
};

struct Step
{
  State state = State::Idle;
  Code code = Code::None;
  std::string message;
  bool has_reference = false;      ///< publish `reference`
  Reference reference;
  bool terminal = false;           ///< this step ended the goal
  double time = 0.0;               ///< s since start (not clamped)
  Eigen::VectorXd desired;         ///< sampled joint positions
  Eigen::VectorXd actual;          ///< measured, empty if none was given
  Eigen::VectorXd error;           ///< desired - actual, empty if none was given
  double position_error = 0.0;     ///< m, contact point vs reference (0 without a measurement)
  double orientation_error = 0.0;  ///< rad
};

/// Tracking error of the tool against the reference, as the controller reports it.
struct TrackingError
{
  double position = 0.0;       ///< m
  double orientation = 0.0;    ///< rad
};

/// Tracking gate: the trajectory clock runs at a rate in [0, 1] that falls with the tracking error, so the reference
/// does not run away from an arm that the controller's twist limits make slower than the trajectory.
struct GateConfig
{
  bool enabled = true;
  double error_low = 0.02;     ///< m and rad: at or below this error (position and orientation) the clock runs at 1
  double error_high = 0.10;    ///< m and rad: at or above this error the clock stops (hold the reference)
  /// A goal is aborted when more wall time than this factor times (trajectory duration + goal time) has passed; <= 0
  /// switches the cap off. The cap is what ends a goal whose arm never catches up.
  double max_goal_wall_time_factor = 4.0;
  /// A goal is aborted early when the gate has been (nearly) closed (rate at or below stall_rate) for this many
  /// seconds AND the tracking error has not decreased by stall_min_progress (m + rad, summed) in that time; <= 0
  /// switches it off. Needs the controller's tracking error, without it nothing is checked.
  double stall_timeout = 20.0;      ///< s
  double stall_rate = 0.05;         ///< clock rate at or below which the gate counts as closed
  double stall_min_progress = 0.005;   ///< m + rad of error reduction that counts as progress
};

struct BridgeConfig
{
  std::vector<std::string> joints;    ///< order of every vector below and of the controller's chain
  FlangeFk fk;
  diff_ik_core::ToolOffset tool;      ///< flange -> contact, the same as the controller's
  Tolerances defaults;                ///< used where a goal gives none
  double twist_dt = 0.01;             ///< s, half width of the central difference for the twist
  GateConfig gate;
};

/// One goal at a time. Not thread safe.
class TrajectoryExecution
{
public:
  explicit TrajectoryExecution(BridgeConfig cfg);

  /// Starts `traj` at time `now` (s). Code::None = running; otherwise the goal is not running and `message` says
  /// why. A goal that is running is replaced (the caller reports the old one as preempted before).
  Code start(const JointTrajectory & traj, const Tolerances & tol, double now, std::string & message);

  /// One control step. `q_meas` is the measured joint positions in the configured order, nullptr if there is no
  /// fresh joint state. While running every step carries a reference; the step that ends the goal carries a final
  /// hold reference (success: the last reference, otherwise the measured pose) with zero twist.
  Step update(
    double now, const Eigen::VectorXd * q_meas, const TrackingError * tracking = nullptr,
    bool contact_phase = false);
  /// `contact_phase` (the manager's contact stroke is on): a force-limited stroke may legitimately stay behind the
  /// reference for long, so the stall abort is not applied and its timer restarts when the phase ends.
  /// With `tracking` (the controller's position and orientation error against the reference) the trajectory clock
  /// advances at gateRate() times real time and the twist is scaled by the same rate; nullptr (no or stale
  /// diagnostics), non-finite values or a disabled gate: the clock runs at real time (no gating, never a hold). The
  /// clock never runs backwards. Goal time: the goal time tolerance counts from the moment the trajectory clock
  /// reaches the end, plus the wall time cap `gate.max_goal_wall_time_factor`.

  /// Clock rate in [0, 1] for a tracking error: 1 at or below error_low, 0 at or above error_high, linear between;
  /// the worse of position and orientation decides.
  static double gateRate(const GateConfig & g, const TrackingError & e);
  /// Rate used by the last update (1 before the first).
  double rate() const {return rate_;}

  /// Ends the running goal as canceled, with a hold reference at the measured pose.
  Step cancel(const Eigen::VectorXd * q_meas);

  State state() const {return state_;}
  const BridgeConfig & config() const {return cfg_;}

private:
  bool toolPose(const Eigen::VectorXd & q, Eigen::Isometry3d & pose) const;
  Step finish(State s, Code c, const std::string & msg, const Eigen::VectorXd * q_meas, const Reference * last);

  BridgeConfig cfg_;
  TrajectorySampler sampler_;
  Tolerances tol_;
  State state_ = State::Idle;
  double t0_ = 0.0;
  double tau_ = 0.0;       ///< trajectory clock, s
  double last_now_ = 0.0;
  double t_end_ = 0.0;     ///< wall time at which the trajectory clock reached the end
  bool ended_ = false;
  double rate_ = 1.0;
  // stall detection: wall time the gate closed, best error seen since then and when it was reached
  bool closed_ = false;
  double closed_since_ = 0.0;
  double best_error_ = 0.0;
  double best_time_ = 0.0;
};

}  // namespace trajectory_reference_bridge
