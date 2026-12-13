#include "collision_audit/sampling.hpp"

#include <algorithm>
#include <cmath>

namespace collision_audit
{

double wrapAngle(double a)
{
  const double pi = 3.14159265358979323846;
  a = std::fmod(a + pi, 2.0 * pi);
  if (a <= 0.0) { a += 2.0 * pi; }
  return a - pi;
}

int substeps(const std::vector<double> & q0, const std::vector<double> & q1, double tcp, double bt, double byaw,
             const SamplingLimits & lim, bool * capped)
{
  double dq = 0.0;
  for (std::size_t i = 0; i < std::min(q0.size(), q1.size()); ++i) { dq = std::max(dq, std::abs(q1[i] - q0[i])); }
  double n = std::max({dq / lim.max_joint_step_rad, tcp / lim.max_tcp_step_m, bt / lim.max_tcp_step_m,
      std::abs(byaw) / lim.max_joint_step_rad, 1.0});
  int k = static_cast<int>(std::ceil(n - 1e-9));
  if (capped) { *capped = k > lim.max_substeps; }
  return std::min(std::max(k, 1), lim.max_substeps);
}

}  // namespace collision_audit
