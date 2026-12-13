/**
 * @file room_plan.hpp
 * @brief ROS-free reader of a room plan (room_plan.json from coverage_planner's room_plan_tool) and the bookkeeping the
 *        manager's room mode needs: columns per stand with the wall each one belongs to, the per-stand scene command, and
 *        the per-face coverage block of the verify result.
 * @details Room mode (manager parameter `room_plan_path`, multi_stand goal) replaces the single-wall steps "plan_stands
 *          for the whole plan" and "one wall direction": the stands, their order and the columns of each come from the
 *          plan, and every column carries the direction of the wall it works on (minus the face normal). Everything
 *          after that (stow, drive, gate, dock, scene, column execution, retry, ledger, tracker) is the single-wall
 *          code. Without `room_plan_path` nothing here is used.
 *
 *          The face coverage numbers are computed from the plan and the column outcomes, not measured:
 *          `planned_percent` is the planner's raster account of the face, `executed_share` the share of the face's
 *          strokes (by pose count) whose columns the tracker has as done, `coverage_percent` their product. The
 *          measured geometric coverage per face is a separate step on the recording (sim_gazebo room_verify.py).
 * @author Lakshya Agarwal <100lakshyaagarwal@gmail.com>
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "manipulation_manager/core/coverage_plan_intents.hpp"
#include "manipulation_manager/core/coverage_source.hpp"
#include "manipulation_manager/core/wall_direction.hpp"

namespace manipulation_manager
{

struct RoomFace
{
  uint32_t patch_id{0};
  std::string name;
  std::string kind;                    ///< "wall" | "ceiling" | "floor"
  std::array<double, 3> normal{0.0, 0.0, 0.0};   ///< into the room
  double area_m2{0.0};
  double full_area_m2{0.0};            ///< the face before the plan's height band cut it (= area_m2 when not cut)
  double planned_percent{0.0};         ///< the planner's account (0 until `accounts` is read)
  bool planned{false};
  size_t stands{0};
};

struct RoomStandFace
{
  uint32_t patch_id{0};
  RawCoveragePlan plan;                ///< poses and strokes of all this stand's columns on the face
};

struct RoomStandPlan
{
  size_t id{0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool corner{false};
  std::vector<RoomStandFace> faces;
};

struct RoomPlan
{
  std::string frame_id;
  bool success{false};
  std::string message;
  std::vector<RoomFace> faces;
  std::vector<RoomStandPlan> stands;   ///< Visiting order.
};

/// Parses the "room_plan/1" JSON text. @throws std::runtime_error for another format, a missing field or a stand
/// that names a face the plan does not list.
RoomPlan parseRoomPlan(const std::string & json_text);
RoomPlan loadRoomPlan(const std::string & path);

/// The plan as the columns the manager runs.
struct RoomColumns
{
  std::vector<CoverageSegmentIntent> intents;        ///< One per column, all stands, plan order; index = column id.
  std::vector<size_t> stand_of;                      ///< Column id -> index into RoomPlan::stands.
  std::vector<size_t> face_of;                       ///< Column id -> index into RoomPlan::faces.
  std::vector<WallDirection> wall_dir;               ///< Column id -> direction of its wall (minus the normal).
};

/// Builds the intents of every face of every stand with `base` (its wall_dir is replaced per face) and labels them
/// "room_<face>_column_<n>" (n = the column id; the collision scorer reads the face and the stage from it). A face whose plan
/// yields no column adds none. @throws std::runtime_error for an invalid plan of a face, a face that is neither a vertical wall
/// nor a ceiling. A ceiling's strokes are horizontal: each plan segment is one column, resampled along its polyline at
/// `z_step_m`, and its wall direction is +z (the tool points up).
///
/// `max_stroke_m` > 0 cuts every column into strokes no longer than that (consecutive pieces share their boundary pose, so
/// no stretch is left out), each its own column id with its own dock, press, contact and retract. A long stroke (a full wall
/// height is 1.6 m) lets the arm's IK drift along it: in the second and third Gazebo runs the stroke ended after 25 of 32
/// waypoints at lift 1.06 m (shoulder and elbow against the ceiling plane of the scene) or with the elbow down against the
/// lift carriage, while the single-wall passes that worked use 0.3 m strokes. 0 = no cut (the plan's columns as they are).
RoomColumns buildRoomColumns(
  const RoomPlan & plan, const CoverageIntentOptions & base, double max_stroke_m = 0.0);

/// The poses of `column` cut into pieces of at most `max_len_m` path length, neighbouring pieces sharing their boundary
/// pose; a column that is short enough, or `max_len_m` <= 0, comes back as the only piece. Exposed for the tests.
std::vector<std::vector<core_types::Pose>> splitStroke(const std::vector<core_types::Pose> & poses, double max_len_m);

/// `command` with {stand_id} and {wall_id} replaced (the id of the stand and of the first face it works on), for the
/// per-stand scene load; text without a placeholder is returned as it is.
std::string substituteStandPlaceholders(const std::string & command, size_t stand_id, uint32_t wall_id);

struct FaceCoverage
{
  uint32_t patch_id{0};
  std::string name;
  std::string kind;
  double area_m2{0.0};
  double full_area_m2{0.0};
  double planned_percent{0.0};
  size_t columns_total{0};
  size_t columns_done{0};
  size_t columns_partial{0};
  size_t columns_failed{0};
  double executed_share{0.0};          ///< 0..1, strokes (pose count) of done columns over all strokes of the face
  double coverage_percent{0.0};        ///< planned_percent * executed_share
  double coverage_of_full_face_percent{0.0};   ///< coverage_percent * area / full area: the band left out counts as not covered
};

struct RoomCoverageSummary
{
  std::vector<FaceCoverage> faces;
  double total_percent{0.0};           ///< area-weighted over the faces (of the planned band)
  double total_of_full_faces_percent{0.0};   ///< the same over the whole faces
  double min_face_percent{0.0};
};

/// Per face and in total from the column outcomes (ids of RoomColumns). A column in none of the lists counts as not run.
/// A face with no column keeps executed_share 0 (it was never given to a stand).
RoomCoverageSummary summarizeRoomCoverage(
  const RoomPlan & plan, const RoomColumns & columns, const std::vector<size_t> & done,
  const std::vector<size_t> & partial, const std::vector<size_t> & failed);

/// The `room` block of the verify result.
nlohmann::json roomCoverageToJson(const RoomCoverageSummary & s, const RoomPlan & plan);

}  // namespace manipulation_manager
