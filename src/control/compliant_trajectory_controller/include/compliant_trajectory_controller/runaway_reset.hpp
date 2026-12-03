#pragma once

#include <cmath>
#include <cstddef>
#include <vector>

#include "admittance_controller/admittance_rule.hpp"

namespace compliant_trajectory_controller
{

/// Joint-space compliance offset that makes `reference + offset` equal the measured joint position, so a runaway reset
/// can restart the integrator where the tool is instead of at the reference. Resetting to the reference when the
/// reference lies past the wall snaps the tool into it (275 to 300 N seen in the MuJoCo two-stand runs; the model in
/// tools/jtac_admittance_model.py gives 130 N against 13 N for this variant). A non-finite entry or a size mismatch
/// gives a zero entry, i.e. the old behaviour for that joint.
inline std::vector<double> measuredContactOffset(
  const std::vector<double> & current, const std::vector<double> & reference)
{
  std::vector<double> offset(reference.size(), 0.0);
  if (current.size() != reference.size()) {
    return offset;
  }
  for (std::size_t i = 0; i < offset.size(); ++i) {
    const double d = current[i] - reference[i];
    offset[i] = std::isfinite(d) ? d : 0.0;
  }
  return offset;
}

/// AdmittanceRule keeps its integrator state protected; this exposes the one thing a reset-to-measured needs.
class SeedableAdmittanceRule : public admittance_controller::AdmittanceRule
{
public:
  using admittance_controller::AdmittanceRule::AdmittanceRule;

  /// Zero velocity and acceleration, joint offset = `offset` (size must be the joint count, else ignored).
  void seedOffset(const std::vector<double> & offset)
  {
    if (static_cast<std::size_t>(admittance_state_.joint_pos.size()) != offset.size()) {
      return;
    }
    admittance_state_.joint_vel.setZero();
    admittance_state_.joint_acc.setZero();
    for (std::size_t i = 0; i < offset.size(); ++i) {
      admittance_state_.joint_pos[static_cast<Eigen::Index>(i)] = offset[i];
    }
  }
};

}  // namespace compliant_trajectory_controller
