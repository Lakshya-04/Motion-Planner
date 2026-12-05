#include "trajectory_reference_bridge/trajectory_reference_bridge_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace trajectory_reference_bridge
{
namespace
{
std::string absolute(const std::string & name, const std::string & leaf)
{
  std::string base = name;
  while (!base.empty() && base.front() == '/') {base.erase(base.begin());}
  return "/" + base + "/" + leaf;
}
}  // namespace

TrajectoryReferenceBridgeNode::TrajectoryReferenceBridgeNode()
: rclcpp::Node("trajectory_reference_bridge")
{
  joints_ = declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>{});
  const auto plugin_name = declare_parameter<std::string>(
    "kinematics.plugin_name", "kinematics_interface_kdl/KinematicsInterfaceKDL");
  const auto plugin_package = declare_parameter<std::string>("kinematics.plugin_package", "kinematics_interface");
  declare_parameter<std::string>("kinematics.base", "");
  tip_ = declare_parameter<std::string>("kinematics.tip", "");
  declare_parameter<double>("kinematics.alpha", 0.0005);
  const auto xyz = declare_parameter<std::vector<double>>("tool.xyz", std::vector<double>{0.0, 0.0, 0.0});
  const auto rpy = declare_parameter<std::vector<double>>("tool.rpy", std::vector<double>{0.0, 0.0, 0.0});
  const auto robot_description = declare_parameter<std::string>("robot_description", "");
  const auto controller = declare_parameter<std::string>("controller_name", "cartesian_tracking_controller");
  frame_id_ = declare_parameter<std::string>("frame_id", "");
  const double rate = declare_parameter<double>("rate", 100.0);
  defaults_.goal_position = declare_parameter<double>("goal_position_tolerance", 0.01);
  defaults_.goal_orientation = declare_parameter<double>("goal_orientation_tolerance", 0.1);
  defaults_.path_position = declare_parameter<double>("path_position_tolerance", 0.0);
  defaults_.path_orientation = declare_parameter<double>("path_orientation_tolerance", 0.0);
  defaults_.goal_time = declare_parameter<double>("default_goal_time_tolerance", 5.0);
  use_joint_tolerances_ = declare_parameter<bool>("use_joint_tolerances", false);
  joint_state_timeout_ = declare_parameter<double>("joint_state_timeout", 0.5);
  gate_.enabled = declare_parameter<bool>("gate_enabled", true);
  gate_.error_low = declare_parameter<double>("gate_error_low", 0.02);
  gate_.error_high = declare_parameter<double>("gate_error_high", 0.10);
  gate_.max_goal_wall_time_factor = declare_parameter<double>("max_goal_wall_time_factor", 4.0);
  gate_.stall_timeout = declare_parameter<double>("stall_timeout", 20.0);
  gate_.stall_min_progress = declare_parameter<double>("stall_min_progress", 0.005);
  publish_posture_ = declare_parameter<bool>("posture_reference_enabled", true);
  diagnostics_timeout_ = declare_parameter<double>("diagnostics_timeout", 0.5);
  // The manager sets this on its controller node (setAdmittanceEngaged) around contact strokes. There is no
  // admittance here: the value is accepted so the call succeeds and is forwarded as the contact phase.
  declare_parameter<std::vector<bool>>(
    "admittance.selected_axes", std::vector<bool>{false, false, false, false, false, false});

  if (joints_.empty() || tip_.empty() || robot_description.empty() || xyz.size() != 3 || rpy.size() != 3 ||
    rate <= 0.0)
  {
    RCLCPP_FATAL(get_logger(), "joints, kinematics.tip, robot_description, tool.xyz/rpy (3 values) and rate are required");
    throw std::runtime_error("trajectory_reference_bridge: bad parameters");
  }

  ik_loader_ = std::make_unique<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>>(
    plugin_package, "kinematics_interface::KinematicsInterface");
  ik_.reset(ik_loader_->createUnmanagedInstance(plugin_name));
  if (!ik_ || !ik_->initialize(robot_description, get_node_parameters_interface(), "kinematics")) {
    throw std::runtime_error("trajectory_reference_bridge: kinematics plugin initialize() failed");
  }

  BridgeConfig cfg;
  cfg.joints = joints_;
  cfg.tool.xyz = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
  cfg.tool.rpy = Eigen::Vector3d(rpy[0], rpy[1], rpy[2]);
  cfg.defaults = defaults_;
  cfg.gate = gate_;
  cfg.twist_dt = std::max(0.5 / rate, 0.002);
  cfg.fk = [this](const Eigen::VectorXd & q, Eigen::Isometry3d & T) {
      return ik_->calculate_link_transform(q, tip_, T);
    };
  exec_ = std::make_unique<TrajectoryExecution>(cfg);
  q_meas_ = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(joints_.size()));

  const std::string self = get_fully_qualified_name();
  pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    absolute(controller, "reference_pose"), rclcpp::SystemDefaultsQoS());
  twist_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
    absolute(controller, "reference_twist"), rclcpp::SystemDefaultsQoS());
  posture_pub_ = create_publisher<sensor_msgs::msg::JointState>(
    absolute(controller, "posture_reference"), rclcpp::SystemDefaultsQoS());
  js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState::SharedPtr m) {onJointState(m);});
  diag_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
    absolute(controller, "diagnostics"), rclcpp::SystemDefaultsQoS(),
    [this](const std_msgs::msg::Float64MultiArray::SharedPtr m) {onDiagnostics(m);});
  // The manager's contact-stroke signals, passed on to the controller's normal-force regulator: the wanted force on
  // target_force_n and the contact phase (any axis selected by admittance.selected_axes). The controller only acts on
  // them when its force.kp / force.ki are set; with its default (off) they change nothing.
  force_pub_ = create_publisher<std_msgs::msg::Float64>(
    absolute(controller, "target_force_n"), rclcpp::QoS(1).reliable().transient_local());
  phase_pub_ = create_publisher<std_msgs::msg::Bool>(
    absolute(controller, "contact_phase"), rclcpp::QoS(1).reliable().transient_local());
  force_sub_ = create_subscription<std_msgs::msg::Float64>(
    self + "/target_force_n", 10, [this](const std_msgs::msg::Float64::SharedPtr m) {
      force_pub_->publish(*m);
    });
  param_cb_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & ps) {
      rcl_interfaces::msg::SetParametersResult r;
      r.successful = true;
      for (const auto & p : ps) {
        if (p.get_name() == "admittance.selected_axes" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL_ARRAY) {
          const auto v = p.as_bool_array();
          std_msgs::msg::Bool phase;
          phase.data = std::any_of(v.begin(), v.end(), [](bool b) {return b;});
          contact_phase_ = phase.data;
          phase_pub_->publish(phase);
        }
      }
      return r;
    });

  server_ = rclcpp_action::create_server<FollowJointTrajectory>(
    this, self + "/follow_joint_trajectory",
    [this](const rclcpp_action::GoalUUID & u, std::shared_ptr<const FollowJointTrajectory::Goal> g) {
      return onGoal(u, g);
    },
    [this](const std::shared_ptr<GoalHandle> g) {return onCancel(g);},
    [this](const std::shared_ptr<GoalHandle> g) {onAccepted(g);});
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / rate)),
    [this]() {onTimer();});
  RCLCPP_INFO(
    get_logger(), "serving %s/follow_joint_trajectory, references to %s",
    self.c_str(), absolute(controller, "reference_pose").c_str());
}

rclcpp_action::GoalResponse TrajectoryReferenceBridgeNode::onGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowJointTrajectory::Goal>)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse TrajectoryReferenceBridgeNode::onCancel(const std::shared_ptr<GoalHandle>)
{
  return rclcpp_action::CancelResponse::ACCEPT;   // handled in the next timer step, with a hold reference
}

Tolerances TrajectoryReferenceBridgeNode::tolerancesOf(const FollowJointTrajectory::Goal & goal) const
{
  Tolerances tol = defaults_;
  const double gt = rclcpp::Duration(goal.goal_time_tolerance).seconds();
  if (gt > 0.0) {tol.goal_time = gt;}
  if (use_joint_tolerances_) {
    const auto by_joint = [this](const std::vector<control_msgs::msg::JointTolerance> & in) {
        std::vector<double> out;
        if (in.empty()) {return out;}
        out.assign(joints_.size(), 0.0);
        for (const auto & jt : in) {
          const auto it = std::find(joints_.begin(), joints_.end(), jt.name);
          if (it != joints_.end() && jt.position > 0.0) {out[static_cast<size_t>(it - joints_.begin())] = jt.position;}
        }
        return out;
      };
    tol.joint_path = by_joint(goal.path_tolerance);
    tol.joint_goal = by_joint(goal.goal_tolerance);
  }
  return tol;
}

void TrajectoryReferenceBridgeNode::onAccepted(const std::shared_ptr<GoalHandle> goal)
{
  const double now = get_clock()->now().seconds();
  if (active_) {
    // a new goal replaces the running one, as in joint_trajectory_controller
    const Step old = exec_->cancel(measured(now));
    if (old.has_reference) {publishReference(old.reference);}
    auto res = std::make_shared<FollowJointTrajectory::Result>();
    res->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
    res->error_string = "preempted by a new goal";
    active_->abort(res);
    active_.reset();
  }
  JointTrajectory tr;
  const auto & g = *goal->get_goal();
  tr.joint_names = g.trajectory.joint_names;
  for (const auto & p : g.trajectory.points) {
    TrajectoryPoint pt;
    pt.time_from_start = rclcpp::Duration(p.time_from_start).seconds();
    pt.positions = Eigen::Map<const Eigen::VectorXd>(p.positions.data(), static_cast<Eigen::Index>(p.positions.size()));
    if (!p.velocities.empty()) {
      pt.velocities = Eigen::Map<const Eigen::VectorXd>(
        p.velocities.data(), static_cast<Eigen::Index>(p.velocities.size()));
    }
    tr.points.push_back(std::move(pt));
  }
  std::string msg;
  const Code c = exec_->start(tr, tolerancesOf(g), now, msg);
  if (c != Code::None) {
    auto res = std::make_shared<FollowJointTrajectory::Result>();
    res->error_code = c == Code::InvalidJoints ? FollowJointTrajectory::Result::INVALID_JOINTS :
      FollowJointTrajectory::Result::INVALID_GOAL;
    res->error_string = msg;
    RCLCPP_WARN(get_logger(), "goal rejected: %s", msg.c_str());
    goal->abort(res);
    return;
  }
  active_ = goal;
  RCLCPP_INFO(get_logger(), "goal accepted: %zu points", g.trajectory.points.size());
}

void TrajectoryReferenceBridgeNode::onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  Eigen::VectorXd q = q_meas_;
  size_t found = 0;
  for (size_t i = 0; i < joints_.size(); ++i) {
    const auto it = std::find(msg->name.begin(), msg->name.end(), joints_[i]);
    const size_t k = static_cast<size_t>(it - msg->name.begin());
    if (it != msg->name.end() && k < msg->position.size()) {
      q(static_cast<Eigen::Index>(i)) = msg->position[k];
      ++found;
    }
  }
  if (found == joints_.size()) {
    q_meas_ = q;
    q_valid_ = true;
    q_stamp_ = get_clock()->now().seconds();
  }
}

void TrajectoryReferenceBridgeNode::onDiagnostics(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
  // cartesian_tracking_controller: data[1] position error (m), data[2] orientation error (rad), NaN when it has none
  if (msg->data.size() < 3 || !std::isfinite(msg->data[1]) || !std::isfinite(msg->data[2])) {return;}
  tracking_.position = msg->data[1];
  tracking_.orientation = msg->data[2];
  tracking_stamp_ = get_clock()->now().seconds();
  tracking_valid_ = true;
}

const TrackingError * TrajectoryReferenceBridgeNode::trackingError(double now)
{
  if (!gate_.enabled) {return nullptr;}
  if (tracking_valid_ && now - tracking_stamp_ <= diagnostics_timeout_) {
    diag_warned_ = false;
    return &tracking_;
  }
  if (!diag_warned_) {
    diag_warned_ = true;
    RCLCPP_WARN(
      get_logger(), "no fresh tracking error on the controller's diagnostics topic: the trajectory clock runs "
      "ungated until one arrives");
  }
  return nullptr;
}

const Eigen::VectorXd * TrajectoryReferenceBridgeNode::measured(double now) const
{
  return (q_valid_ && now - q_stamp_ <= joint_state_timeout_) ? &q_meas_ : nullptr;
}

void TrajectoryReferenceBridgeNode::publishReference(const Reference & ref)
{
  const auto stamp = get_clock()->now();
  geometry_msgs::msg::PoseStamped p;
  p.header.stamp = stamp;
  p.header.frame_id = frame_id_;
  const Eigen::Quaterniond q(ref.pose.linear());
  p.pose.position.x = ref.pose.translation().x();
  p.pose.position.y = ref.pose.translation().y();
  p.pose.position.z = ref.pose.translation().z();
  p.pose.orientation.x = q.x();
  p.pose.orientation.y = q.y();
  p.pose.orientation.z = q.z();
  p.pose.orientation.w = q.w();
  geometry_msgs::msg::TwistStamped t;
  t.header = p.header;
  t.twist.linear.x = ref.twist[0];
  t.twist.linear.y = ref.twist[1];
  t.twist.linear.z = ref.twist[2];
  t.twist.angular.x = ref.twist[3];
  t.twist.angular.y = ref.twist[4];
  t.twist.angular.z = ref.twist[5];
  twist_pub_->publish(t);
  pose_pub_->publish(p);
}

void TrajectoryReferenceBridgeNode::publishPosture(const Eigen::VectorXd & q_planned)
{
  if (!publish_posture_ || q_planned.size() != static_cast<Eigen::Index>(joints_.size())) {return;}
  sensor_msgs::msg::JointState m;
  m.header.stamp = get_clock()->now();
  m.name = joints_;
  m.position.assign(q_planned.data(), q_planned.data() + q_planned.size());
  posture_pub_->publish(m);
}

void TrajectoryReferenceBridgeNode::finishGoal(const Step & step)
{
  if (step.has_reference) {publishReference(step.reference);}
  auto res = std::make_shared<FollowJointTrajectory::Result>();
  res->error_string = step.message;
  switch (step.state) {
    case State::Succeeded:
      res->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
      active_->succeed(res);
      break;
    case State::Canceled:
      res->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
      active_->canceled(res);
      break;
    default:
      res->error_code = (step.code == Code::PathToleranceViolated || step.code == Code::Stalled) ? FollowJointTrajectory::Result::PATH_TOLERANCE_VIOLATED :
        step.code == Code::GoalToleranceViolated ? FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED :
        step.code == Code::InvalidJoints ? FollowJointTrajectory::Result::INVALID_JOINTS :
        FollowJointTrajectory::Result::INVALID_GOAL;
      active_->abort(res);
      break;
  }
  RCLCPP_INFO(get_logger(), "goal ended: %s", step.message.c_str());
  active_.reset();
}

void TrajectoryReferenceBridgeNode::onTimer()
{
  if (!active_) {return;}
  const double now = get_clock()->now().seconds();
  const Eigen::VectorXd * q = measured(now);
  if (active_->is_canceling()) {
    finishGoal(exec_->cancel(q));
    return;
  }
  const Step step = exec_->update(now, q, trackingError(now), contact_phase_);
  if (!step.terminal && step.has_reference) {
    publishReference(step.reference);
    publishPosture(step.desired);
  }
  if (step.state == State::Running) {
    auto fb = std::make_shared<FollowJointTrajectory::Feedback>();
    fb->joint_names = joints_;
    const auto fill = [this](trajectory_msgs::msg::JointTrajectoryPoint & pt, const Eigen::VectorXd & v) {
        pt.positions.assign(v.data(), v.data() + v.size());
      };
    fill(fb->desired, step.desired);
    if (step.actual.size() != 0) {
      fill(fb->actual, step.actual);
      fill(fb->error, step.error);
    }
    fb->header.stamp = get_clock()->now();
    active_->publish_feedback(fb);
  } else if (step.terminal) {
    finishGoal(step);
  }
}

}  // namespace trajectory_reference_bridge
