// Interpolation between recorded states (ROS-free). The arm moves slowly, so between two recorded states the pose is
// interpolated linearly in joint space (and the base pose in x, y, yaw) with a step small enough that a graze between
// samples is caught: at most `max_tcp_step_m` of TCP travel, `max_joint_step_rad` of any joint, and the same limits
// for the base translation and yaw.
#pragma once

#include <vector>

namespace collision_audit
{

struct SamplingLimits
{
  double max_tcp_step_m = 0.01;
  double max_joint_step_rad = 0.01;
  int max_substeps = 5000;           // cap per gap (a log hole of minutes does not stall the audit)
};

// Number of equal intervals between two states (>= 1); 1 means no intermediate state.
// `tcp_travel_m` is the straight-line TCP distance of the two states (the caller's forward kinematics), the
// base deltas are the planar translation and the wrapped yaw change.
int substeps(const std::vector<double> & q0, const std::vector<double> & q1, double tcp_travel_m,
             double base_translation_m, double base_yaw_rad, const SamplingLimits & lim, bool * capped = nullptr);

double wrapAngle(double a);          // to (-pi, pi]

}  // namespace collision_audit
