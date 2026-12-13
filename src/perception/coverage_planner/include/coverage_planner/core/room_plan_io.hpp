// Room plan files: the room scene (room_scene.json from scenario_sync.room) in, the room plan
// (room_plan.json: ordered stands, per stand the faces it works with their coverage poses, and the
// per-face coverage account) out. The manipulation manager reads the plan in room mode; this is the
// only coupling between the two (the file format, documented in docs/coverage_planner.md, "Room plan
// file"). Pure core: no ROS.
#pragma once

#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "coverage_planner/core/room_coverage.hpp"
#include "coverage_planner/core/surface_patch.hpp"

namespace coverage_planner
{

/// One face of the room scene beyond what a SurfacePatch carries.
struct RoomFaceInfo
{
  uint32_t id{0};
  std::string name;
};

struct RoomScene
{
  std::string frame_id{"odom"};
  std::vector<SurfacePatch> patches;     ///< In file order (ids as in the file).
  std::vector<RoomFaceInfo> faces;       ///< Parallel to `patches`.
  std::vector<double> full_area_m2;      ///< Area of each face before clipWallsToBand (empty = not clipped, the patch area).
};

/// Reads room_scene.json (the wall_scene.json layout with a `kind` per entry). With
/// `include_ceiling` false the ceiling (and floor) entries are dropped. Normals point into the room.
/// @throws std::runtime_error when the file is missing or malformed.
RoomScene loadRoomScene(const std::string & json_path, bool include_ceiling);

/// Clips the walls' extent to the height band [z_lo, z_hi] (world z); ceiling and floor are untouched.
/// @throws std::invalid_argument when the band is empty or a wall lies outside it.
void clipWallsToBand(RoomScene & scene, double z_lo, double z_hi);

/// What the tool wrote besides the plan, so a plan file says how it was made.
struct RoomPlanMeta
{
  std::string scene_path;
  double z_lo{0.0};
  double z_hi{0.0};
  bool band{false};
  double pad_depth_m{0.0};
};

/// The plan file: format "room_plan/1". Per stand (visiting order, id = position) and per patch the
/// stand works on: the extents, and the poses and strokes of all its columns on that patch
/// (`coverage.path.poses` position/orientation, `coverage.segments` start/end index, the same layout
/// as final_lifted_and_expanded of coverage_output.json). `accounts` is the per-face coverage account.
nlohmann::json roomPlanToJson(
  const RoomCoveragePlan & plan, const RoomScene & scene, const RoomPlanMeta & meta);

}  // namespace coverage_planner
