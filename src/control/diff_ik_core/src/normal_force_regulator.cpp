#include "diff_ik_core/normal_force_regulator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace diff_ik_core
{

std::string validate(const NormalForceParams & p)
{
  const auto fin = [](double x) {return std::isfinite(x);};
  if (!fin(p.target_force_n) || p.target_force_n < 0.0) {return "target_force_n must be finite and >= 0";}
  if (!fin(p.kp) || p.kp < 0.0) {return "kp must be finite and >= 0";}
  if (!fin(p.ki) || p.ki < 0.0) {return "ki must be finite and >= 0";}
  if (!fin(p.deadband_n) || p.deadband_n < 0.0) {return "deadband_n must be finite and >= 0";}
  if (!fin(p.max_speed) || p.max_speed <= 0.0) {return "max_speed must be finite and > 0";}
  if (!fin(p.max_offset) || p.max_offset <= 0.0) {return "max_offset must be finite and > 0";}
  if (!fin(p.filter_tau) || p.filter_tau < 0.0) {return "filter_tau must be finite and >= 0";}
  if (!fin(p.contact_force_n) || p.contact_force_n < 0.0) {return "contact_force_n must be finite and >= 0";}
  if (!fin(p.free_space_speed) || p.free_space_speed < 0.0) {return "free_space_speed must be finite and >= 0";}
  if (!fin(p.release_speed) || p.release_speed <= 0.0) {return "release_speed must be finite and > 0";}
  return "";
}

NormalForceRegulator::NormalForceRegulator(const NormalForceParams & params)
: p_(params)
{
  if (const std::string err = validate(p_); !err.empty()) {
    throw std::invalid_argument("NormalForceParams: " + err);
  }
}

void NormalForceRegulator::setTarget(double target_force_n)
{
  if (std::isfinite(target_force_n) && target_force_n >= 0.0) {
    p_.target_force_n = target_force_n;
  }
}

void NormalForceRegulator::reset()
{
  filtered_ = 0.0;
  have_filter_ = false;
  integral_ = 0.0;
  offset_ = 0.0;
}

NormalForceOutput NormalForceRegulator::step(double force_n, bool active, double dt)
{
  NormalForceOutput out;
  const bool valid = std::isfinite(force_n) && std::isfinite(dt) && dt > 0.0;
  if (!valid || !active || !p_.enabled()) {
    // release: the PI state goes, the offset walks back to zero, the filter restarts at the next valid sample
    integral_ = 0.0;
    have_filter_ = false;
    if (std::isfinite(dt) && dt > 0.0) {
      const double step = p_.release_speed * dt;
      offset_ = std::fabs(offset_) <= step ? 0.0 : offset_ - std::copysign(step, offset_);
    }
    out.offset = offset_;
    out.filtered_force = std::isfinite(force_n) ? force_n : 0.0;
    return out;
  }

  if (!have_filter_ || p_.filter_tau <= 0.0) {
    filtered_ = force_n;
    have_filter_ = true;
  } else {
    filtered_ += dt / (p_.filter_tau + dt) * (force_n - filtered_);
  }

  double e = p_.target_force_n - filtered_;
  if (std::fabs(e) <= p_.deadband_n) {
    e = 0.0;
  } else {
    e -= std::copysign(p_.deadband_n, e);
  }

  const double integral_try = integral_ + e * dt;
  double v = p_.kp * e + p_.ki * integral_try;
  const double v_clamped = std::clamp(v, -p_.max_speed, p_.max_speed);
  bool saturated = v_clamped != v;
  v = v_clamped;
  if (filtered_ < p_.contact_force_n && v > p_.free_space_speed) {
    v = p_.free_space_speed;
    saturated = true;
  }
  // conditional integration: freeze while saturated in the direction of the error
  if (!saturated || (e * v) < 0.0) {
    integral_ = integral_try;
  }

  double off = offset_ + v * dt;
  if (std::fabs(off) > p_.max_offset) {
    off = std::copysign(p_.max_offset, off);
    saturated = true;
    // no speed against the stop; a speed away from it stays
    if (v * off > 0.0) {v = 0.0;}
  }
  offset_ = off;

  out.speed = v;
  out.offset = offset_;
  out.filtered_force = filtered_;
  out.error = e;
  out.active = true;
  out.saturated = saturated;
  return out;
}

}  // namespace diff_ik_core
