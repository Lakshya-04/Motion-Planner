#include "diff_ik_core/null_space_costs.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "diff_ik_core/jacobian_quality.hpp"

namespace diff_ik_core
{

namespace
{
double weightAt(const Eigen::VectorXd & w, Eigen::Index i)
{
  return i < w.size() ? w(i) : 1.0;
}
}  // namespace

JointCenteringCost::JointCenteringCost(Eigen::VectorXd weights)
: weights_(std::move(weights)) {}

JointVector JointCenteringCost::ascent(
  const JointRef & q, const JointRef & lower, const JointRef & upper) const
{
  JointVector g = JointVector::Zero(q.size());
  for (Eigen::Index i = 0; i < q.size(); ++i) {
    if (i >= lower.size() || i >= upper.size() || !isLimitedJoint(lower(i), upper(i))) {continue;}
    const double range = upper(i) - lower(i);
    g(i) = -weightAt(weights_, i) * (q(i) - 0.5 * (lower(i) + upper(i))) / (range * range);
  }
  return g;
}

LimitAvoidanceCost::LimitAvoidanceCost(double zone, Eigen::VectorXd weights)
: zone_(std::clamp(zone, 1e-6, 0.5)), weights_(std::move(weights)) {}

JointVector LimitAvoidanceCost::ascent(
  const JointRef & q, const JointRef & lower, const JointRef & upper) const
{
  JointVector g = JointVector::Zero(q.size());
  for (Eigen::Index i = 0; i < q.size(); ++i) {
    if (i >= lower.size() || i >= upper.size() || !isLimitedJoint(lower(i), upper(i))) {continue;}
    const double range = upper(i) - lower(i);
    const double x = (q(i) - lower(i)) / range;   // 0 at the lower limit, 1 at the upper
    double push = 0.0;
    if (x < zone_) {
      push = (zone_ - std::max(x, 0.0)) / zone_ + (x < 0.0 ? -x / zone_ : 0.0);
    } else if (x > 1.0 - zone_) {
      push = -((std::min(x, 1.0) - (1.0 - zone_)) / zone_ + (x > 1.0 ? (x - 1.0) / zone_ : 0.0));
    }
    g(i) = weightAt(weights_, i) * push / range;
  }
  return g;
}

JointEndBiasCost::JointEndBiasCost(int joint_index, double onset)
: index_(joint_index), onset_(std::clamp(onset, 0.0, 0.999)) {}

JointVector JointEndBiasCost::ascent(
  const JointRef & q, const JointRef & lower, const JointRef & upper) const
{
  JointVector g = JointVector::Zero(q.size());
  if (index_ < 0 || index_ >= q.size() || index_ >= lower.size() || index_ >= upper.size()) {
    return g;
  }
  const double range = upper(index_) - lower(index_);
  if (!(range > 0.0)) {return g;}
  const double half = 0.5 * range;
  const double d = (q(index_) - 0.5 * (lower(index_) + upper(index_))) / half;   // -1 .. 1
  const double excess = std::max(0.0, std::abs(d) - onset_) / (1.0 - onset_);
  g(index_) = -(d < 0.0 ? -1.0 : 1.0) * excess * excess / half;
  return g;
}

JointPostureCost::JointPostureCost(
  double gain, double max_speed, Eigen::VectorXd weights, std::vector<bool> continuous)
: gain_(std::isfinite(gain) ? std::max(gain, 0.0) : 0.0),
  max_speed_(std::isfinite(max_speed) ? max_speed : 0.0),
  weights_(std::move(weights)), continuous_(std::move(continuous)) {}

void JointPostureCost::setTarget(const JointRef & target)
{
  if (target.size() < 1 || target.size() > kMaxJoints || !target.allFinite()) {
    clearTarget();
    return;
  }
  target_ = target;
  active_ = true;
}

void JointPostureCost::clearTarget()
{
  active_ = false;
}

JointVector JointPostureCost::error(const JointRef & q) const
{
  if (!active_ || target_.size() != q.size()) {return JointVector::Zero(q.size());}
  JointVector e = target_ - q;
  for (Eigen::Index i = 0; i < e.size() && i < static_cast<Eigen::Index>(continuous_.size()); ++i) {
    if (continuous_[static_cast<size_t>(i)]) {
      e(i) = std::remainder(e(i), 2.0 * M_PI);   // in [-pi, pi]
    }
  }
  return e;
}

JointVector JointPostureCost::ascent(
  const JointRef & q, const JointRef &, const JointRef &) const
{
  JointVector g = error(q);
  for (Eigen::Index i = 0; i < g.size(); ++i) {g(i) *= gain_ * weightAt(weights_, i);}
  const double norm = g.norm();
  if (max_speed_ > 0.0 && norm > max_speed_) {g *= max_speed_ / norm;}
  if (!(max_speed_ > 0.0)) {g.setZero();}
  return g;
}

JointVector combinedAscent(
  const std::vector<NullSpaceTerm> & terms, const JointRef & q,
  const JointRef & lower, const JointRef & upper)
{
  JointVector sum = JointVector::Zero(q.size());
  for (const auto & t : terms) {
    if (!t.cost) {continue;}
    const JointVector a = t.cost->ascent(q, lower, upper);
    if (a.size() == q.size()) {sum += t.gain * a;}
  }
  return sum;
}

}  // namespace diff_ik_core
