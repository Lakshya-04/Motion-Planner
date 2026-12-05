/**
 * @file normal_force_regulator.hpp
 * @brief Force regulation along the contact normal for a pose-tracking velocity controller.
 * @details The tracker moves the contact point to a reference pose and knows nothing about force, so a stroke whose
 *          reference lies a little behind the wall presses with whatever the wall stiffness makes of that
 *          depth. This regulator closes a force loop on the normal axis only. Per cycle, with n the unit normal
 *          pointing INTO the wall and F the pressing force (N, positive pressing, the convention of the
 *          JTAC force limiter: F = -force.z of the tool-axes wrench):
 *
 *              F_f  = low-pass(F, time constant tau)
 *              e    = F_target - F_f, shrunk towards zero by the deadband
 *              v    = clamp(kp e + ki integral(e), +-max_speed)           (m/s along n)
 *              off  = clamp(integral(v), +-max_offset)                    (m along n)
 *
 *          The controller adds `off n` to the reference position and `v n` to the reference twist, so the pose
 *          feedback and the feed-forward agree and the pose loop does not fight the correction (an admittance
 *          offset: the force error drives a velocity, the offset is its integral). Free-space guard: while the
 *          filtered force is below `contact_force_n`, the approach speed (v > 0) is capped at
 *          `free_space_speed`, as in force_core::ForceLimiter.
 *
 *          Gate: while `active` is false (not the contact phase, or no valid force) the velocity is 0, the PI
 *          state is cleared and the offset is released towards 0 at `release_speed`. A non-finite force counts
 *          as inactive. Anti-windup: the integral stops growing while the output or the offset is saturated in
 *          the direction of the error. Plain C++ and Eigen-free, no ROS, no clock, no allocation.
 *
 *          Limits: one axis, no wall model, no stability analysis against the contact stiffness and the loop
 *          delay (keep kp small: kp times the wall stiffness is a loop gain in 1/s, which must stay well
 *          below the control rate).
 * @author Lakshya Agarwal <100lakshyaagarwal@gmail.com>
 */
#pragma once

#include <string>

namespace diff_ik_core
{

struct NormalForceParams
{
  double target_force_n = 10.0;      ///< wanted pressing force while active, N, >= 0
  double kp = 0.0;                   ///< m/s per N; 0 disables the regulator (default)
  double ki = 0.0;                   ///< m/s per N s, >= 0
  double deadband_n = 1.0;           ///< no correction for |error| below this, N, >= 0
  double max_speed = 0.01;           ///< limit on |v|, m/s, > 0
  double max_offset = 0.02;          ///< limit on |offset|, m, > 0
  double filter_tau = 0.05;          ///< force low-pass time constant, s, >= 0 (0 = none)
  double contact_force_n = 0.5;      ///< in contact when the filtered force is at least this, N, >= 0
  double free_space_speed = 0.002;   ///< cap on v > 0 while not in contact, m/s, >= 0
  double release_speed = 0.01;       ///< offset decay rate while inactive, m/s, > 0
  bool enabled() const {return kp > 0.0 || ki > 0.0;}
};

/// Empty string if every field is in range, else what is wrong.
std::string validate(const NormalForceParams & p);

struct NormalForceOutput
{
  double speed = 0.0;          ///< v, m/s along the into-wall normal
  double offset = 0.0;         ///< m along the into-wall normal, to add to the reference position
  double filtered_force = 0.0; ///< N
  double error = 0.0;          ///< N, target minus filtered force, after the deadband
  bool active = false;         ///< the regulator acted this cycle
  bool saturated = false;      ///< speed or offset at its limit
};

class NormalForceRegulator
{
public:
  /// @throws std::invalid_argument if `validate` rejects the parameters.
  explicit NormalForceRegulator(const NormalForceParams & params = {});

  /// `force_n` is the measured pressing force (positive pressing); `active` the contact-phase gate;
  /// `dt` > 0, s. A non-finite force or dt <= 0 is treated as inactive.
  NormalForceOutput step(double force_n, bool active, double dt);

  /// Change the wanted force (N, >= 0, finite; anything else is ignored). The PI state is kept.
  void setTarget(double target_force_n);

  /// Clear the filter, the integral and the offset.
  void reset();

  double offset() const {return offset_;}
  const NormalForceParams & params() const {return p_;}

private:
  NormalForceParams p_;
  double filtered_ = 0.0;
  bool have_filter_ = false;
  double integral_ = 0.0;
  double offset_ = 0.0;
};

}  // namespace diff_ik_core
