// Coverage of a surface made of several planar facets (a folded wall: a corner, a bay, a
// polyline in plan). Each facet is a SurfacePatch with its own (u, v) frame, planned with the
// existing planner (planPatchCoverage); the facets are ordered along the polyline and every pair
// of neighbours gets a transition (retract along the normal of one facet, approach along the
// normal of the next) so a caller can treat each panel as its own stand / wall.
//
// Not a mesh planner: facets are planar rectangles built from a vertical-wall polyline. A general
// triangle mesh needs the Noether / parameterise-then-sweep route listed in docs/ROADMAP.md.
// Pure core: no ROS.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "coverage_planner/core/coverage_from_scan.hpp"
#include "coverage_planner/core/surface_patch.hpp"
#include "coverage_planner/core/tool_coverage_profile.hpp"
#include "coverage_planner/core/types.hpp"

namespace coverage_planner
{

/// Which side of the polyline (looking from its first vertex to its last) the tool works from.
enum class WorkingSide { kLeft, kRight };

/**
 * @brief One vertical facet per polyline segment, between z_min and z_max.
 * @details Facet i spans vertices i and i+1, id = first_id + i. The normal points to the working
 *          side; u runs along the segment on the right side and against it on the left side
 *          (u x v = normal, v = +z), so `u_min` is always 0 and `u_max` the segment length.
 * @throws std::invalid_argument for fewer than two vertices, a zero-length segment or an empty
 *         height range.
 */
std::vector<SurfacePatch> makeFacetedWall(
  const std::vector<Eigen::Vector2d> & polyline_xy, double z_min, double z_max, WorkingSide side,
  uint32_t first_id = 0, const std::string & frame_id = "map");

/// Transition between two consecutive panels: retract off the first panel's last pose along its
/// normal, move in the free space, approach the next panel's first pose along its normal.
struct FacetTransition
{
  size_t from_panel{0};           ///< Index into FacetedCoveragePlan::panels.
  size_t to_panel{0};
  Pose retract;                   ///< Last pose of `from_panel` moved `retract_m` along its normal.
  Pose approach;                  ///< First pose of `to_panel` moved `retract_m` along its normal.
  double dihedral_deg{180.0};     ///< Angle between the two facets on the working side (180 = flat).
  bool concave{false};            ///< True when the working side is the inside of the fold.
  /// Straight retract -> approach move stays at least `min_clearance_m` off both facets.
  bool chord_clear{false};
};

struct FacetPanelPlan
{
  size_t facet_index{0};          ///< Index into the input facet list.
  SurfacePatch patch;
  ScanCoverageResult coverage;    ///< The existing planner's result for this panel alone.
};

struct FacetedCoverageOptions
{
  ScanCoverageOptions coverage;   ///< Passed to planPatchCoverage for every panel.
  double retract_m{0.15};         ///< Distance off the surface along the facet normal.
  double min_clearance_m{0.02};   ///< Required clearance of the transition chord to both facets.
  /// When set, the traversal starts at the end of the polyline nearer to this point (world x, y).
  bool use_start_hint{false};
  Eigen::Vector2d start_hint{Eigen::Vector2d::Zero()};
};

struct FacetedCoveragePlan
{
  bool success{false};            ///< Every panel planned.
  std::string message;
  std::vector<FacetPanelPlan> panels;        ///< In traversal order.
  std::vector<FacetTransition> transitions;  ///< panels.size() - 1 entries.
};

/**
 * @brief Plan every facet with planPatchCoverage and order them along the polyline.
 * @details Facets must be consecutive (the end of facet i is the start of facet i+1 in the
 *          polyline sense; the check is that consecutive patches share a boundary point within
 *          1 cm). Obstacles are not handled here (pass none); a failed panel sets success false
 *          with the panel id in `message`, the other panels are still planned.
 */
FacetedCoveragePlan planFacetedCoverage(
  const std::vector<SurfacePatch> & facets, const ToolCoverageProfile & tool,
  const FacetedCoverageOptions & options = {});

}  // namespace coverage_planner
