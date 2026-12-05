#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "controller_interface/controller_interface.hpp"
#include "joint_impedance_core/joint_impedance.hpp"
#include "kinematics_interface/kinematics_interface.hpp"
#include "pluginlib/class_loader.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace joint_impedance_controller
{

/// Value of diagnostics.data[0].
enum class Status : int
{
  Ok = 0,
  Saturated = 1,      ///< at least one joint torque hit its limit
  BadJointState = 2,  ///< non-finite position or velocity: torque 0 this cycle
  BiasMissing = 3,    ///< no bias received yet: PD-only for this cycle
  KinematicsFailed = 4,  ///< posture enabled and the Jacobian failed: torque 0 this cycle
};

// Joint impedance law (joint_impedance_core) as a ros2_control controller writing joint efforts.
// Topics, parameters and the caveats are in the README.
class JointImpedanceController : public controller_interface::ControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Vec
  {
    std::vector<double> v;
    uint64_t seq = 0;   // 0 = nothing received
  };

  bool readState(Eigen::VectorXd & q, Eigen::VectorXd & qd, Eigen::VectorXd * hw_bias) const;
  void writeZero();
  void publishDiagnostics(Status status, double max_tau);

  std::vector<std::string> joints_;
  std::string bias_interface_;     // "" = none; else the <joint>/<name> state interface carrying the bias
  bool bias_from_topic_ = false;
  double bias_timeout_ = 0.1;
  double target_duration_ = 2.0;
  double diagnostics_period_ = 0.1;
  size_t n_ = 0;

  // Null-space posture term (posture.enabled, default off): the Jacobian of the chain base -> tip comes from a
  // kinematics_interface plugin, the same way cartesian_tracking_controller gets it.
  bool posture_enabled_ = false;
  std::string tip_;
  std::unique_ptr<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>> ik_loader_;
  std::unique_ptr<kinematics_interface::KinematicsInterface> ik_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> jac_;
  Eigen::MatrixXd jacobian_dyn_;

  std::unique_ptr<joint_impedance_core::JointImpedance> law_;
  Eigen::VectorXd q_, qd_, bias_, tau_;
  bool have_bias_ = false;
  bool engaged_ = false;
  rclcpp::Time bias_rx_;
  double since_diag_ = 1e9;

  // subscribers write, the control loop reads
  realtime_tools::RealtimeBuffer<Vec> bias_in_;
  realtime_tools::RealtimeBuffer<Vec> target_in_;
  uint64_t bias_seq_ = 0, target_seq_ = 0;     // callbacks only
  uint64_t seen_bias_ = 0, seen_target_ = 0;   // control loop only

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr bias_sub_, target_sub_;
  std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64MultiArray>> diag_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>> rt_diag_;
};

}  // namespace joint_impedance_controller
