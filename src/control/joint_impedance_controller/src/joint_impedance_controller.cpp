#include "joint_impedance_controller/joint_impedance_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace joint_impedance_controller
{
namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

template<typename T>
void declareIfMissing(rclcpp_lifecycle::LifecycleNode & node, const std::string & name, const T & v)
{
  if (!node.has_parameter(name)) {
    node.declare_parameter(name, v);
  }
}

// A per-joint parameter given as one value (broadcast) or one per joint.
Eigen::VectorXd perJoint(const std::vector<double> & in, size_t n, const std::string & name)
{
  if (in.size() == 1) {
    return Eigen::VectorXd::Constant(static_cast<Eigen::Index>(n), in[0]);
  }
  if (in.size() != n) {
    throw std::invalid_argument(name + " needs 1 or " + std::to_string(n) + " values");
  }
  return Eigen::Map<const Eigen::VectorXd>(in.data(), static_cast<Eigen::Index>(n));
}
}  // namespace

controller_interface::InterfaceConfiguration
JointImpedanceController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & j : joints_) {
    config.names.push_back(j + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return config;
}

controller_interface::InterfaceConfiguration
JointImpedanceController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & j : joints_) {
    config.names.push_back(j + "/" + hardware_interface::HW_IF_POSITION);
  }
  for (const auto & j : joints_) {
    config.names.push_back(j + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  if (!bias_interface_.empty()) {
    for (const auto & j : joints_) {
      config.names.push_back(j + "/" + bias_interface_);
    }
  }
  return config;
}

controller_interface::CallbackReturn JointImpedanceController::on_init()
{
  try {
    auto & n = *get_node();
    declareIfMissing(n, "joints", std::vector<std::string>{});
    declareIfMissing(n, "kp", std::vector<double>{});
    declareIfMissing(n, "kd", std::vector<double>{});
    declareIfMissing(n, "effort_limits", std::vector<double>{});
    declareIfMissing(n, "ramp_time", 1.0);
    declareIfMissing(n, "ramp_bias", false);
    declareIfMissing(n, "torque_rate_limit", 0.0);
    declareIfMissing(n, "bias.source", std::string("none"));       // none | topic | interface
    declareIfMissing(n, "bias.interface", std::string("gravity"));  // state interface name for source: interface
    declareIfMissing(n, "bias.timeout", 0.1);
    declareIfMissing(n, "target_duration", 2.0);
    declareIfMissing(n, "diagnostics_rate", 10.0);
    // Null-space posture term, off by default. Needs a Jacobian: kinematics.* names the chain (base -> tip) and the
    // kinematics_interface plugin, as in cartesian_tracking_controller. The chain must contain exactly `joints`.
    declareIfMissing(n, "posture.enabled", false);
    declareIfMissing(n, "posture.kp", std::vector<double>{});
    declareIfMissing(n, "posture.kd", std::vector<double>{});
    declareIfMissing(n, "posture.q", std::vector<double>{});
    declareIfMissing(n, "posture.projector_damping", 1e-4);
    declareIfMissing(
      n, "kinematics.plugin_name", std::string("kinematics_interface_kdl/KinematicsInterfaceKDL"));
    declareIfMissing(n, "kinematics.plugin_package", std::string("kinematics_interface"));
    declareIfMissing(n, "kinematics.base", std::string(""));
    declareIfMissing(n, "kinematics.tip", std::string(""));
    declareIfMissing(n, "kinematics.alpha", 0.0005);
    // The interface list is needed before configure (the controller manager asks for it on load).
    joints_ = n.get_parameter("joints").as_string_array();
    if (n.get_parameter("bias.source").as_string() == "interface") {
      bias_interface_ = n.get_parameter("bias.interface").as_string();
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_node()->get_logger(), "on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn JointImpedanceController::on_configure(
  const rclcpp_lifecycle::State &)
{
  auto & node = *get_node();
  const auto logger = node.get_logger();
  auto fail = [&](const std::string & msg) {
      RCLCPP_ERROR(logger, "%s", msg.c_str());
      return controller_interface::CallbackReturn::ERROR;
    };

  joints_ = node.get_parameter("joints").as_string_array();
  n_ = joints_.size();
  if (n_ == 0 || n_ > 16) {
    return fail("joints must list 1 to 16 joints");
  }
  const std::string source = node.get_parameter("bias.source").as_string();
  if (source != "none" && source != "topic" && source != "interface") {
    return fail("bias.source must be none, topic or interface");
  }
  bias_from_topic_ = source == "topic";
  bias_interface_ = source == "interface" ? node.get_parameter("bias.interface").as_string() : "";
  if (source == "interface" && bias_interface_.empty()) {
    return fail("bias.interface is empty");
  }
  bias_timeout_ = node.get_parameter("bias.timeout").as_double();
  target_duration_ = node.get_parameter("target_duration").as_double();
  if (!std::isfinite(target_duration_) || target_duration_ < 0.0) {
    return fail("target_duration must be >= 0");
  }
  const double diag_rate = node.get_parameter("diagnostics_rate").as_double();
  diagnostics_period_ = diag_rate > 0.0 ? 1.0 / diag_rate : -1.0;

  try {
    joint_impedance_core::Params p;
    p.kp = perJoint(node.get_parameter("kp").as_double_array(), n_, "kp");
    p.kd = perJoint(node.get_parameter("kd").as_double_array(), n_, "kd");
    // No default: a torque limit that is not the joint's real effort limit is a hazard.
    const auto lim = node.get_parameter("effort_limits").as_double_array();
    if (lim.empty()) {
      return fail("effort_limits is required (one value or one per joint, from the joint effort limits)");
    }
    p.tau_limit = perJoint(lim, n_, "effort_limits");
    p.ramp_time = node.get_parameter("ramp_time").as_double();
    p.ramp_bias = node.get_parameter("ramp_bias").as_bool();
    p.tau_rate_limit = node.get_parameter("torque_rate_limit").as_double();
    posture_enabled_ = node.get_parameter("posture.enabled").as_bool();
    if (posture_enabled_) {
      p.posture_kp = perJoint(node.get_parameter("posture.kp").as_double_array(), n_, "posture.kp");
      const auto pkd = node.get_parameter("posture.kd").as_double_array();
      p.posture_kd = pkd.empty() ? Eigen::VectorXd::Zero(static_cast<Eigen::Index>(n_)) :
        perJoint(pkd, n_, "posture.kd");
      const auto pq = node.get_parameter("posture.q").as_double_array();
      if (pq.size() != n_) {
        return fail("posture.q needs one preferred position per joint");
      }
      p.q_posture = Eigen::Map<const Eigen::VectorXd>(pq.data(), static_cast<Eigen::Index>(n_));
      p.projector_damping = node.get_parameter("posture.projector_damping").as_double();
      tip_ = node.get_parameter("kinematics.tip").as_string();
      if (tip_.empty() || node.get_parameter("kinematics.base").as_string().empty()) {
        return fail("posture.enabled needs kinematics.base and kinematics.tip");
      }
      if (get_robot_description().empty()) {
        return fail("posture.enabled needs the robot_description");
      }
      ik_.reset();   // before the loader that owns its library is replaced
      ik_loader_ = std::make_unique<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>>(
        node.get_parameter("kinematics.plugin_package").as_string(),
        "kinematics_interface::KinematicsInterface");
      ik_.reset(ik_loader_->createUnmanagedInstance(
          node.get_parameter("kinematics.plugin_name").as_string()));
      if (!ik_->initialize(
          get_robot_description(), node.get_node_parameters_interface(), "kinematics"))
      {
        return fail("kinematics plugin initialize() failed");
      }
      jac_.resize(6, static_cast<Eigen::Index>(n_));
      jac_.setZero();
      jacobian_dyn_ = Eigen::MatrixXd::Zero(6, static_cast<Eigen::Index>(n_));
    } else {
      ik_.reset();
      ik_loader_.reset();
    }
    law_ = std::make_unique<joint_impedance_core::JointImpedance>(p);
  } catch (const std::exception & e) {
    return fail(std::string("on_configure: ") + e.what());
  }

  q_ = Eigen::VectorXd::Zero(n_);
  qd_ = Eigen::VectorXd::Zero(n_);
  bias_ = Eigen::VectorXd::Zero(n_);
  tau_ = Eigen::VectorXd::Zero(n_);
  bias_in_.writeFromNonRT(Vec{});
  target_in_.writeFromNonRT(Vec{});

  if (bias_from_topic_) {
    bias_sub_ = node.create_subscription<std_msgs::msg::Float64MultiArray>(
      "~/bias", rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr m) {
        if (m->data.size() != n_) {
          RCLCPP_WARN(get_node()->get_logger(), "bias needs one value per joint, in joint order");
          return;
        }
        Vec in;
        in.v = m->data;
        in.seq = ++bias_seq_;
        bias_in_.writeFromNonRT(in);
      });
  }
  target_sub_ = node.create_subscription<std_msgs::msg::Float64MultiArray>(
    "~/target", rclcpp::SystemDefaultsQoS(),
    [this](const std_msgs::msg::Float64MultiArray::SharedPtr m) {
      const bool finite = std::all_of(m->data.begin(), m->data.end(), [](double x) {return std::isfinite(x);});
      if (m->data.size() != n_ || !finite) {
        RCLCPP_WARN(get_node()->get_logger(), "target needs one finite position per joint, in joint order");
        return;
      }
      Vec in;
      in.v = m->data;
      in.seq = ++target_seq_;
      target_in_.writeFromNonRT(in);
    });

  diag_pub_ = node.create_publisher<std_msgs::msg::Float64MultiArray>(
    "~/diagnostics", rclcpp::SystemDefaultsQoS());
  rt_diag_ = std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
    diag_pub_);
  rt_diag_->msg_.data.assign(3, kNaN);   // status, gain_scale, max |tau|
  rt_diag_->msg_.layout.dim.resize(3);
  const char * const labels[3] = {"status", "gain_scale", "max_abs_torque"};
  for (size_t i = 0; i < 3; ++i) {
    rt_diag_->msg_.layout.dim[i].label = labels[i];
    rt_diag_->msg_.layout.dim[i].size = 1;
    rt_diag_->msg_.layout.dim[i].stride = 1;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

bool JointImpedanceController::readState(
  Eigen::VectorXd & q, Eigen::VectorXd & qd, Eigen::VectorXd * hw_bias) const
{
  bool ok = true;
  for (size_t j = 0; j < n_; ++j) {
    const auto p = state_interfaces_[j].get_optional();
    const auto v = state_interfaces_[n_ + j].get_optional();
    q(j) = p ? *p : kNaN;
    qd(j) = v ? *v : kNaN;
    ok = ok && std::isfinite(q(j)) && std::isfinite(qd(j));
    if (hw_bias != nullptr) {
      const auto b = state_interfaces_[2 * n_ + j].get_optional();
      (*hw_bias)(j) = b ? *b : kNaN;
    }
  }
  return ok;
}

void JointImpedanceController::writeZero()
{
  for (auto & c : command_interfaces_) {
    (void)c.set_value(0.0);
  }
}

controller_interface::CallbackReturn JointImpedanceController::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (!readState(q_, qd_, nullptr)) {
    RCLCPP_ERROR(get_node()->get_logger(), "joint state is not finite at activation");
    return controller_interface::CallbackReturn::ERROR;
  }
  // Desired position = the measured one, gains ramp from zero: the first torque is the bias alone.
  law_->engage(q_);
  engaged_ = true;
  have_bias_ = false;
  since_diag_ = 1e9;
  // messages from before activation do not count
  seen_bias_ = bias_in_.readFromNonRT()->seq;
  seen_target_ = target_in_.readFromNonRT()->seq;
  writeZero();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn JointImpedanceController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  engaged_ = false;
  writeZero();
  return controller_interface::CallbackReturn::SUCCESS;
}

void JointImpedanceController::publishDiagnostics(Status status, double max_tau)
{
  if (diagnostics_period_ < 0.0 || since_diag_ < diagnostics_period_) {
    return;
  }
  if (rt_diag_ && rt_diag_->trylock()) {
    rt_diag_->msg_.data[0] = static_cast<double>(static_cast<int>(status));
    rt_diag_->msg_.data[1] = law_->gainScale();
    rt_diag_->msg_.data[2] = max_tau;
    rt_diag_->unlockAndPublish();
    since_diag_ = 0.0;
  }
}

controller_interface::return_type JointImpedanceController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  since_diag_ += period.seconds();
  if (!engaged_) {
    writeZero();
    return controller_interface::return_type::OK;
  }

  Eigen::VectorXd hw_bias;
  const bool use_hw_bias = !bias_interface_.empty();
  if (use_hw_bias) {
    hw_bias.resize(static_cast<Eigen::Index>(n_));
  }
  if (!readState(q_, qd_, use_hw_bias ? &hw_bias : nullptr)) {
    writeZero();
    publishDiagnostics(Status::BadJointState, 0.0);
    return controller_interface::return_type::OK;
  }

  // Target: a new one starts a minimum-jerk move from the current desired position.
  const auto * tg = target_in_.readFromRT();
  if (tg->seq != seen_target_) {
    seen_target_ = tg->seq;
    law_->setTarget(Eigen::Map<const Eigen::VectorXd>(tg->v.data(), static_cast<Eigen::Index>(n_)), target_duration_);
  }

  // Bias: topic (with a freshness check), a hardware state interface, or none.
  const Eigen::VectorXd * bias = nullptr;
  Status status = Status::Ok;
  if (bias_from_topic_) {
    const auto * b = bias_in_.readFromRT();
    if (b->seq != seen_bias_) {
      seen_bias_ = b->seq;
      bias_rx_ = time;
      have_bias_ = true;
      bias_ = Eigen::Map<const Eigen::VectorXd>(b->v.data(), static_cast<Eigen::Index>(n_));
    }
    if (!have_bias_) {
      status = Status::BiasMissing;   // PD-only until the first bias arrives
    } else if (bias_timeout_ > 0.0 && (time - bias_rx_).seconds() > bias_timeout_) {
      // A stale bias means the arm weight is no longer compensated: do not keep driving torques.
      writeZero();
      RCLCPP_ERROR_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 1000, "bias is stale, stopping the controller");
      return controller_interface::return_type::ERROR;
    } else {
      bias = &bias_;
    }
  } else if (use_hw_bias) {
    if (!hw_bias.allFinite()) {
      writeZero();
      publishDiagnostics(Status::BadJointState, 0.0);
      return controller_interface::return_type::OK;
    }
    bias = &hw_bias;
  }

  joint_impedance_core::Input in;
  in.q = &q_;
  in.qd = &qd_;
  in.bias = bias;
  if (posture_enabled_) {
    if (!ik_->calculate_jacobian(q_, tip_, jac_)) {
      writeZero();
      publishDiagnostics(Status::KinematicsFailed, 0.0);
      return controller_interface::return_type::OK;
    }
    jacobian_dyn_ = jac_;   // the core takes a dynamic MatrixXd
    in.jacobian = &jacobian_dyn_;
  }
  const auto s = law_->step(in, period.seconds(), tau_);
  if (s == joint_impedance_core::Status::InvalidInput) {
    writeZero();
    publishDiagnostics(Status::BadJointState, 0.0);
    return controller_interface::return_type::OK;
  }
  if (s == joint_impedance_core::Status::Saturated && status == Status::Ok) {
    status = Status::Saturated;
  }
  for (size_t j = 0; j < n_; ++j) {
    (void)command_interfaces_[j].set_value(tau_(static_cast<Eigen::Index>(j)));
  }
  publishDiagnostics(status, tau_.cwiseAbs().maxCoeff());
  return controller_interface::return_type::OK;
}

}  // namespace joint_impedance_controller

PLUGINLIB_EXPORT_CLASS(
  joint_impedance_controller::JointImpedanceController, controller_interface::ControllerInterface)
