/**
 * @file trajectory_reference_bridge_node.hpp
 * @brief ROS node around bridge_core: follow_joint_trajectory action in, reference_pose / reference_twist out.
 * @author Lakshya Agarwal <100lakshyaagarwal@gmail.com>
 */
#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <kinematics_interface/kinematics_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "trajectory_reference_bridge/bridge_core.hpp"

namespace trajectory_reference_bridge
{

class TrajectoryReferenceBridgeNode : public rclcpp::Node
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;

  TrajectoryReferenceBridgeNode();

private:
  rclcpp_action::GoalResponse onGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const FollowJointTrajectory::Goal> goal);
  rclcpp_action::CancelResponse onCancel(const std::shared_ptr<GoalHandle> goal);
  void onAccepted(const std::shared_ptr<GoalHandle> goal);
  void onTimer();
  void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg);

  void onDiagnostics(const std_msgs::msg::Float64MultiArray::SharedPtr msg);
  const TrackingError * trackingError(double now);
  const Eigen::VectorXd * measured(double now) const;
  void publishReference(const Reference & ref);
  void publishPosture(const Eigen::VectorXd & q_planned);
  Tolerances tolerancesOf(const FollowJointTrajectory::Goal & goal) const;
  void finishGoal(const Step & step);

  std::unique_ptr<TrajectoryExecution> exec_;
  std::unique_ptr<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>> ik_loader_;
  std::unique_ptr<kinematics_interface::KinematicsInterface> ik_;
  std::string tip_;

  std::vector<std::string> joints_;
  Tolerances defaults_;
  bool use_joint_tolerances_ = false;
  double joint_state_timeout_ = 0.5;
  std::string frame_id_;

  GateConfig gate_;
  double diagnostics_timeout_ = 0.5;
  TrackingError tracking_;
  double tracking_stamp_ = -1.0;
  bool tracking_valid_ = false;
  bool diag_warned_ = false;
  bool publish_posture_ = true;
  std::atomic<bool> contact_phase_{false};   // set from the parameter callback, read by the timer

  Eigen::VectorXd q_meas_;
  double q_stamp_ = -1.0;
  bool q_valid_ = false;

  std::shared_ptr<GoalHandle> active_;

  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr server_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr posture_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr diag_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr force_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr force_pub_;   // to the controller's ~/target_force_n
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr phase_pub_;      // to the controller's ~/contact_phase
  rclcpp::TimerBase::SharedPtr timer_;
  OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace trajectory_reference_bridge
