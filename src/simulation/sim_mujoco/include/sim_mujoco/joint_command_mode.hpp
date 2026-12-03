#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace sim_mujoco
{

/**
 * Per-joint command mode of the MuJoCo plugin (ROS-free, host-tested).
 *
 * A joint is in velocity mode when a controller claims `<joint>/velocity` and nobody claims
 * `<joint>/position`. In that mode the position set point is advanced by velocity * dt each control
 * cycle (the same integration the planar base uses), instead of staying at the last position command,
 * which with a velocity-only controller is the start pose forever (the servo then lags the start by
 * about kv/kp * velocity and never closes). A joint whose position is claimed (alone or together with
 * velocity) stays in position mode and is not touched. With no joint in velocity mode nothing changes.
 */
class JointCommandMode
{
public:
  JointCommandMode() = default;
  explicit JointCommandMode(const std::vector<std::string> & joint_names)
  : names_(joint_names), claim_pos_(joint_names.size(), false), claim_vel_(joint_names.size(), false),
    velocity_mode_(joint_names.size(), false), target_(joint_names.size(), 0.0) {}

  /// Mode rule: velocity claimed and position not claimed.
  static bool isVelocityMode(bool position_claimed, bool velocity_claimed)
  {
    return velocity_claimed && !position_claimed;
  }

  /// Apply a ros2_control mode switch ("joint/interface" names). Returns the joints that ENTERED
  /// velocity mode; the caller seeds each with seed() from the measured position (no jump).
  std::vector<size_t> switchInterfaces(
    const std::vector<std::string> & start, const std::vector<std::string> & stop)
  {
    for (const auto & s : stop) {
      mark(s, false);
    }
    for (const auto & s : start) {
      mark(s, true);
    }
    std::vector<size_t> entered;
    for (size_t i = 0; i < names_.size(); ++i) {
      const bool now = isVelocityMode(claim_pos_[i], claim_vel_[i]);
      if (now && !velocity_mode_[i]) {
        entered.push_back(i);
      }
      velocity_mode_[i] = now;
    }
    return entered;
  }

  bool velocityMode(size_t i) const {return i < velocity_mode_.size() && velocity_mode_[i];}

  /// Set the integrated target (call for each joint returned by switchInterfaces()).
  void seed(size_t i, double measured_position) {target_[i] = measured_position;}

  /// Largest distance the target may lead the MEASURED position (rad or m; the helper does not know
  /// the joint type, so one constant, like the base's kMaxBaseLag). Stops a blocked joint from winding
  /// its target up (servo force grows with target - q).
  static constexpr double kMaxLead = 0.1;

  /// Advance the integrated target by velocity * dt (a non-finite velocity counts as zero), keep it
  /// within kMaxLead of the measured position and return it. Only meaningful while velocityMode(i).
  double integrate(size_t i, double velocity, double dt, double measured_position)
  {
    if (std::isfinite(velocity) && std::isfinite(dt)) {
      target_[i] += velocity * dt;
    }
    if (std::isfinite(measured_position)) {
      target_[i] = std::clamp(target_[i], measured_position - kMaxLead, measured_position + kMaxLead);
    }
    return target_[i];
  }

private:
  void mark(const std::string & name, bool value)
  {
    const auto slash = name.rfind('/');
    if (slash == std::string::npos) {
      return;
    }
    const std::string joint = name.substr(0, slash);
    const std::string iface = name.substr(slash + 1);
    for (size_t i = 0; i < names_.size(); ++i) {
      if (names_[i] == joint) {
        if (iface == "position") {
          claim_pos_[i] = value;
        } else if (iface == "velocity") {
          claim_vel_[i] = value;
        }
      }
    }
  }

  std::vector<std::string> names_;
  std::vector<bool> claim_pos_, claim_vel_, velocity_mode_;
  std::vector<double> target_;
};

}  // namespace sim_mujoco
