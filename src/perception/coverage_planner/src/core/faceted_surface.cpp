#include "coverage_planner/core/faceted_surface.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace coverage_planner
{

namespace
{
Eigen::Vector3d toVec(const Pose & p)
{
  return Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
}

Pose offsetPose(const Pose & p, const Eigen::Vector3d & delta)
{
  Pose r = p;
  r.position.x += delta.x();
  r.position.y += delta.y();
  r.position.z += delta.z();
  return r;
}

/// The two ends of a vertical facet's base line (v = 0), world.
void baseEnds(const SurfacePatch & p, Eigen::Vector3d & a, Eigen::Vector3d & b)
{
  a = p.point(p.u_min, p.v_min);
  b = p.point(p.u_max, p.v_min);
}

/// Smallest distance of `pt` above `patch` over the patch extent, or +inf when `pt` does not
/// project inside the extent.
double heightAbove(const SurfacePatch & patch, const Eigen::Vector3d & pt)
{
  const Eigen::Vector3d uvn = patch.project(pt);
  if (!patch.contains(uvn.x(), uvn.y())) {
    return std::numeric_limits<double>::infinity();
  }
  return uvn.z();
}
}  // namespace

std::vector<SurfacePatch> makeFacetedWall(
  const std::vector<Eigen::Vector2d> & polyline_xy, double z_min, double z_max, WorkingSide side,
  uint32_t first_id, const std::string & frame_id)
{
  if (polyline_xy.size() < 2) {
    throw std::invalid_argument("makeFacetedWall: need at least two vertices");
  }
  if (!(z_max > z_min)) {
    throw std::invalid_argument("makeFacetedWall: empty height range");
  }
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  std::vector<SurfacePatch> out;
  for (size_t i = 0; i + 1 < polyline_xy.size(); ++i) {
    const Eigen::Vector2d a2 = polyline_xy[i];
    const Eigen::Vector2d b2 = polyline_xy[i + 1];
    const double len = (b2 - a2).norm();
    if (len < 1e-6) {
      throw std::invalid_argument("makeFacetedWall: zero-length segment");
    }
    const Eigen::Vector3d d(
      (b2.x() - a2.x()) / len, (b2.y() - a2.y()) / len, 0.0);
    const Eigen::Vector3d a(a2.x(), a2.y(), z_min);
    const Eigen::Vector3d b(b2.x(), b2.y(), z_min);
    // Right: n = d x up, u = d. Left: n = up x d, u = -d (origin moves to the far end).
    const Eigen::Vector3d n = (side == WorkingSide::kRight) ? d.cross(up) : up.cross(d);
    const Eigen::Vector3d origin = (side == WorkingSide::kRight) ? a : b;
    out.push_back(
      makeSurfacePatch(
        origin, n, 0.0, len, 0.0, z_max - z_min, first_id + static_cast<uint32_t>(i), frame_id,
        up));
  }
  return out;
}

FacetedCoveragePlan planFacetedCoverage(
  const std::vector<SurfacePatch> & facets, const ToolCoverageProfile & tool,
  const FacetedCoverageOptions & options)
{
  FacetedCoveragePlan plan;
  if (facets.empty()) {
    plan.message = "no facets";
    return plan;
  }
  // Consecutive facets must meet: facet i's base-line end nearest facet i+1 is shared with it.
  for (size_t i = 0; i + 1 < facets.size(); ++i) {
    Eigen::Vector3d a0, a1, b0, b1;
    baseEnds(facets[i], a0, a1);
    baseEnds(facets[i + 1], b0, b1);
    const double gap = std::min(
      {(a0 - b0).norm(), (a0 - b1).norm(), (a1 - b0).norm(), (a1 - b1).norm()});
    if (gap > 0.01) {
      plan.message = "facets " + std::to_string(facets[i].id) + " and " +
        std::to_string(facets[i + 1].id) + " do not share a vertex (gap " +
        std::to_string(gap) + " m)";
      return plan;
    }
  }

  // Traversal order: polyline order, reversed when the hint is nearer the far end.
  std::vector<size_t> order(facets.size());
  for (size_t i = 0; i < order.size(); ++i) {order[i] = i;}
  if (options.use_start_hint) {
    Eigen::Vector3d first_a, first_b, last_a, last_b;
    baseEnds(facets.front(), first_a, first_b);
    baseEnds(facets.back(), last_a, last_b);
    const Eigen::Vector3d h(options.start_hint.x(), options.start_hint.y(), first_a.z());
    const double d_first = std::min((h - first_a).norm(), (h - first_b).norm());
    const double d_last = std::min((h - last_a).norm(), (h - last_b).norm());
    if (d_last < d_first) {std::reverse(order.begin(), order.end());}
  }

  plan.success = true;
  for (size_t k : order) {
    FacetPanelPlan panel;
    panel.facet_index = k;
    panel.patch = facets[k];
    panel.coverage = planPatchCoverage(facets[k], {}, tool, options.coverage);
    if (!panel.coverage.success || panel.coverage.final_plan.path.poses.empty()) {
      plan.success = false;
      plan.message += "panel " + std::to_string(facets[k].id) + " failed: " +
        panel.coverage.message + "; ";
    }
    plan.panels.push_back(std::move(panel));
  }

  for (size_t i = 0; i + 1 < plan.panels.size(); ++i) {
    const FacetPanelPlan & from = plan.panels[i];
    const FacetPanelPlan & to = plan.panels[i + 1];
    FacetTransition t;
    t.from_panel = i;
    t.to_panel = i + 1;
    const double c = std::clamp(from.patch.normal.dot(to.patch.normal), -1.0, 1.0);
    // Angle between the surfaces on the working side: 180 for coplanar, 90 for a square inside
    // corner, 270 for a square outside corner.
    const Eigen::Vector3d shared = [&]() {
        Eigen::Vector3d a0, a1, b0, b1;
        baseEnds(from.patch, a0, a1);
        baseEnds(to.patch, b0, b1);
        return (((a0 - b0).norm() < 0.01 || (a0 - b1).norm() < 0.01) ? a0 : a1);
      }();
    // Facet direction away from the shared vertex, for each facet, in the horizontal plane.
    auto awayFromShared = [&](const SurfacePatch & p) {
        Eigen::Vector3d a, b;
        baseEnds(p, a, b);
        Eigen::Vector3d d = ((a - shared).norm() < (b - shared).norm()) ? (b - a) : (a - b);
        d.z() = 0.0;
        return d.normalized();
      };
    const Eigen::Vector3d da = awayFromShared(from.patch);
    const Eigen::Vector3d db = awayFromShared(to.patch);
    const double wedge = std::acos(std::clamp(da.dot(db), -1.0, 1.0)) * 180.0 / M_PI;
    // The tool side is the inside of the wedge when each normal points toward the other facet.
    const bool inside = from.patch.normal.dot(db) > 0.0 && to.patch.normal.dot(da) > 0.0;
    t.concave = inside;
    t.dihedral_deg = inside ? wedge : 360.0 - wedge;
    if (std::abs(c - 1.0) < 1e-9) {t.dihedral_deg = 180.0; t.concave = false;}

    if (!from.coverage.final_plan.path.poses.empty() &&
      !to.coverage.final_plan.path.poses.empty())
    {
      const Pose last = from.coverage.final_plan.path.poses.back().pose;
      const Pose first = to.coverage.final_plan.path.poses.front().pose;
      t.retract = offsetPose(last, from.patch.normal * options.retract_m);
      t.approach = offsetPose(first, to.patch.normal * options.retract_m);
      const Eigen::Vector3d p0 = toVec(t.retract);
      const Eigen::Vector3d p1 = toVec(t.approach);
      t.chord_clear = true;
      for (int s = 0; s <= 20; ++s) {
        const Eigen::Vector3d p = p0 + (p1 - p0) * (s / 20.0);
        // Only the facet whose extent the point projects into constrains it, and only from
        // the working side (a point behind a facet is inside the wall).
        if (heightAbove(from.patch, p) < options.min_clearance_m ||
          heightAbove(to.patch, p) < options.min_clearance_m)
        {
          t.chord_clear = false;
          break;
        }
      }
    }
    plan.transitions.push_back(t);
  }
  return plan;
}

}  // namespace coverage_planner
