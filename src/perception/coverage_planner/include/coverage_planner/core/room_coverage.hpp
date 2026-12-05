// Room-level coverage: every face of an enclosed room (walls, ceiling, optionally a floor) planned
// as one job. The input is a set of planar patches (SurfacePatch) and the robot's reach and
// footprint; the output is an ordered list of stands (base poses inside the room), each with the
// columns (a rectangle of one patch) it covers, the per-column coverage plan and a per-surface
// coverage account measured from the planned strokes against the patch raster.
//
// What it does, in order:
//   1. Room volume: the vertical patches' bottom edges form the room outline in plan. A stand is
//      allowed where the base disc (footprint radius plus wall clearance) is inside the outline,
//      clear of every wall segment and of the listed obstacles.
//   2. Walls: a stand works from a fixed distance in front of its wall (the nearest allowed one by
//      default). It reaches a window of columns around its own position; the window follows from the
//      stated arm reach, the lift range and the wall height (the worst height of the wall sets the
//      half width). A wall is cut into disjoint column intervals, one stand each.
//   3. Corners: at a corner of two walls one stand in the corner reaches the end columns of both
//      walls. Those columns are owned by that stand, the rest of each wall is cut between the
//      corner intervals, so no column is covered twice and none is left out. When the corner stand
//      is not allowed or does not reach, each wall takes its corner columns on its own.
//   4. Ceiling and floor: the patch is cut into tiles small enough for the horizontal reach at the
//      tool height (the arm reach and the lift range give the ring a stand reaches); each tile gets
//      the nearest allowed stand that reaches all of its corners. A tile no allowed stand reaches
//      is split; if it still cannot be reached the surface is reported as not planned.
//   5. Order: wall stands first by nearest neighbour from the start (or the lowest-left stand)
//      improved by 2-opt, then the floor, then the ceiling stands the same way.
//   6. Accounting: the strokes of every column are replayed on the full patch raster
//      (CoverageVerifier) and the percent of cells covered is reported per patch, with the number of
//      cells owned by no column and by more than one.
//
// The reach model is parametric (a sphere around the arm shoulder, which the lift moves between two
// heights), so the planner needs no reachability map. A caller that has one can check each stand
// with it (reachability::planHorizontalStands takes the same footprint check) or replace the
// parametric reach by the map; the data structures here do not change.
//
// Not handled: obstacles on a patch (a window, a door; pass none), non-vertical facets other than a
// horizontal floor or ceiling, the base path between stands, the arm base being offset from the base
// centre. Pure core: no ROS.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "coverage_planner/core/coverage_from_scan.hpp"
#include "coverage_planner/core/surface_patch.hpp"
#include "coverage_planner/core/tool_coverage_profile.hpp"

namespace coverage_planner
{

/// The robot as far as room planning needs it.
struct RoomReach
{
  double arm_reach_m{1.0};          ///< Radius of the sphere around the arm shoulder the tool point can reach.
  double lift_min_m{0.0};           ///< Lift travel (shoulder height = lift + arm_mount_offset_z).
  double lift_max_m{1.2};
  double arm_mount_offset_z{0.4};   ///< Shoulder height above the lift's zero.
  double footprint_radius_m{0.35};  ///< Base footprint as a disc around the stand.
  double wall_clearance_m{0.10};    ///< Extra distance kept from every wall and obstacle.
  double reach_margin_m{0.02};      ///< Safety taken off every reach window.
};

/// Axis-aligned box in plan (a column, a cabinet) the base must keep clear of.
struct RoomObstacle2D
{
  double x_min{0.0};
  double x_max{0.0};
  double y_min{0.0};
  double y_max{0.0};
};

struct RoomCoverageOptions
{
  RoomReach reach;
  ScanCoverageOptions coverage;      ///< Raster resolution, planner, pattern for every column.
  /// Distance of a wall stand from its wall; negative = the nearest allowed (footprint + clearance).
  double stand_distance_m{-1.0};
  bool use_corner_stands{true};
  double min_stand_separation_m{0.05};  ///< checkRoomPlan flags two stands closer than this.
  /// `success` needs every patch at least this percent covered by the planned strokes (and planned,
  /// without gaps or double ownership).
  double required_coverage_percent{99.9};
  std::vector<RoomObstacle2D> obstacles;
  bool use_start{false};
  Eigen::Vector2d start_xy{Eigen::Vector2d::Zero()};  ///< World x, y the base starts from.
};

/// One rectangle of a patch a stand covers, and the plan for it.
struct StandColumns
{
  size_t patch_index{0};             ///< Index into the input patches.
  uint32_t patch_id{0};
  SurfaceKind kind{SurfaceKind::kWall};
  double u_min{0.0};                 ///< Extent in the parent patch's (u, v).
  double u_max{0.0};
  double v_min{0.0};
  double v_max{0.0};
  SurfacePatch sub_patch;            ///< The parent restricted to that extent (same frame).
  ScanCoverageResult coverage;       ///< planPatchCoverage on `sub_patch`.
};

struct RoomStand
{
  Eigen::Vector2d xy{Eigen::Vector2d::Zero()};  ///< Base position (arm base) in the room frame.
  double yaw{0.0};                   ///< Facing the wall (corner: the corner); 0 for ceiling and floor.
  bool corner{false};                ///< Serves the end columns of two walls.
  std::vector<StandColumns> columns;
};

/// Coverage of one patch measured from the planned strokes.
struct SurfaceAccount
{
  size_t patch_index{0};
  uint32_t patch_id{0};
  SurfaceKind kind{SurfaceKind::kWall};
  bool planned{false};               ///< Every column of the patch was planned.
  size_t target_cells{0};
  size_t covered_cells{0};
  double covered_percent{0.0};
  double mean_overlap{0.0};          ///< Strokes per covered cell (strip overlap, not double ownership).
  size_t unowned_cells{0};           ///< Cells in no stand's columns (gaps).
  size_t multiply_owned_cells{0};    ///< Cells in the columns of more than one stand (double coverage).
  size_t stands{0};
  std::string message;
};

struct RoomCoveragePlan
{
  bool success{false};               ///< Every patch planned, every cell owned once, every patch covered
                                     ///< to at least `required_coverage_percent`.
  std::string message;
  std::vector<RoomStand> stands;     ///< In visiting order.
  std::vector<SurfaceAccount> accounts;  ///< One per input patch, input order.
  double min_covered_percent{0.0};
  double mean_covered_percent{0.0};
  double path_length_m{0.0};         ///< Straight-line length of the stand order from the start.
};

/// True when the base disc at `xy` is inside the room outline of `patches`' vertical faces, at least
/// footprint + clearance from every wall segment and obstacle.
bool standAllowedInRoom(
  const std::vector<SurfacePatch> & patches, const RoomCoverageOptions & options,
  const Eigen::Vector2d & xy);

/**
 * @brief Plan every patch of the room.
 * @details Never throws for a patch that cannot be reached: it is reported in `accounts` with
 *          `planned == false` and `success` is false. Invalid input (no wall, non-positive reach or
 *          resolution) sets `message` and returns no stands.
 */
RoomCoveragePlan planRoomCoverage(
  const std::vector<SurfacePatch> & patches, const ToolCoverageProfile & tool,
  const RoomCoverageOptions & options = {});

/// Independent re-check of a plan: stands inside the room and outside wall clearance, stands apart,
/// every column corner within the arm reach of its stand. Empty when all hold.
std::vector<std::string> checkRoomPlan(
  const RoomCoveragePlan & plan, const std::vector<SurfacePatch> & patches,
  const ToolCoverageProfile & tool, const RoomCoverageOptions & options);

}  // namespace coverage_planner
