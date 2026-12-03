// Wall detection from a (live) point cloud: plane fit + the wall_scene.json the coverage planner reads.
//
//   points (in the target frame) --scene_model::fitPlane (RANSAC + PCA)--> plane + extents
//   --> wall_scene.json (schema of coverage_planner test/data/wall_scene.json) + walls.pcd (inliers,
//       label = wall id), which wall_coverage_service_node and the manager's coverage path read.
//
// ROS-free, no PCL: reuses scene_model's plane fit; swap in PCL multi-plane segmentation behind
// the same function when several walls per scan are needed (docs/perception_live.md).
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json_fwd.hpp>

#include "scene_model/core/plane_fit.hpp"
#include "scene_model/core/types.hpp"

namespace wall_detector
{

struct WallDetectionParams
{
  scene_model::PlaneFitParams plane;
  /// Points farther than this from the viewpoint are ignored (0 = no limit).
  double max_range_m{0.0};
  /// Reject a fit whose inliers are fewer than this fraction of the points.
  double min_inlier_fraction{0.3};
};

struct WallDetection
{
  scene_model::PlaneFit fit;
  double inlier_fraction{0.0};
  size_t num_points{0};
  std::vector<scene_model::Vec3> inlier_points;  ///< The inliers (what walls.pcd holds).
};

/// Dominant plane of `points`. `viewpoint` (the sensor origin, same frame) orients the normal
/// toward the sensor (the wall's outward normal faces the robot) and applies `max_range_m`.
/// Returns nullopt when there is no plane with enough inliers.
std::optional<WallDetection> detectWall(
  const std::vector<scene_model::Vec3> & points, const scene_model::Vec3 & viewpoint,
  const WallDetectionParams & params = {});

std::vector<scene_model::Vec3> transformPoints(
  const std::vector<scene_model::Vec3> & points, const scene_model::Transform & transform);

/// A rectangular hole in a wall (door, window, vent), in the wall's (u, v) frame about the fit's origin.
/// This is what wall_scene.json `openings[]` holds (`uv_on_wall`), what coverage_planner's loadWallScene reads.
struct WallOpeningRect
{
  std::string kind{"opening"};  ///< "door", "window", "opening" (a scan cannot tell them apart).
  std::string name;             ///< Free text: the prior surface id, or "scan_hole".
  std::string origin{"scan"};   ///< "scan" or "prior".
  double u_min{0}, u_max{0}, v_min{0}, v_max{0};
};

/// The wall as the coverage planner's wall_scene.json (one wall, no obstacles, `openings[]` as given).
/// plane_abcd = (n, -n . origin); origin / basis / extents / flatness (mm) from the fit.
nlohmann::json wallSceneJson(
  const scene_model::PlaneFit & fit, uint32_t wall_id, const std::string & frame_id,
  const std::string & source, const std::vector<WallOpeningRect> & openings = {});

/// Appends `openings` to `scene["openings"]` for `wall_id` (ids continue after the existing ones) as
/// {id, parent_wall, kind, name, origin, uv_on_wall:{u:[..], v:[..]}}. With `skip_duplicates`, a rectangle
/// whose overlap with an existing opening of the wall is at least `dup_iou` (intersection over union) is
/// dropped, so a prior's window and the same window seen in the scan are listed once. Returns how many were added.
size_t appendOpenings(
  nlohmann::json & scene, uint32_t wall_id, const std::vector<WallOpeningRect> & openings,
  bool skip_duplicates = true, double dup_iou = 0.5);

/// Detects rectangular holes (regions with no points) inside the extent of the fitted wall.
struct OpeningDetectionParams
{
  double cell_m{0.04};         ///< Grid cell in the wall's (u, v); must exceed the point spacing on the wall.
  size_t min_points_per_cell{1};  ///< A cell with fewer inlier points counts as empty.
  double min_size_m{0.20};     ///< Smaller holes (both sides) are noise or sparse sampling, dropped.
  double min_fill{0.85};       ///< Empty cells over bounding-box cells: how rectangular the hole must be.
  /// Holes touching an edge of the wall's extent are kept (a door to the floor, a window to the ceiling),
  /// unless they span the wall's full width or height (then it is a gap, not an opening).
  bool allow_edge_openings{true};
};

/// Holes in the wall seen in `points` (the inliers, e.g. WallDetection::inlier_points) expressed in
/// the fit's (u, v). Edges are snapped to the nearest point just outside the hole (error about one point
/// spacing). Limits: a hole in the cloud is also what an occluder's shadow or a dropout looks like, and a
/// hole whose rectangle is not axis-aligned in (u, v) is reported as its bounding box if it is still 85 %
/// filled, otherwise dropped. Needs a dense scan of the wall.
std::vector<WallOpeningRect> detectOpenings(
  const scene_model::PlaneFit & fit, const std::vector<scene_model::Vec3> & points,
  const OpeningDetectionParams & params = {});

/// Writes `dir/wall_scene.json` and `dir/walls.pcd` (the inlier points, label = wall id), each
/// through a temporary file and a rename so a reader never sees half a file. Returns the json path.
std::string writeWallScene(
  const std::string & dir, const scene_model::PlaneFit & fit,
  const std::vector<scene_model::Vec3> & points, uint32_t wall_id, const std::string & frame_id,
  const std::string & source, const std::vector<WallOpeningRect> & openings = {});

}  // namespace wall_detector
