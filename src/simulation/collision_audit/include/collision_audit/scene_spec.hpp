// The scene the robot is checked against, as oriented boxes in the world frame (ROS-free).
//   - a wall scene JSON (room_scene.json, wall_scene*.json, the coverage scene): one thin box per wall, behind the
//     face, named room_<name> when the entry has a `name` (room_east) else wall_<id>;
//   - an ASCII .pcd (the sim wall cloud): one box per occupied voxel, all in the object `scene_cloud`.
#pragma once

#include <Eigen/Dense>
#include <istream>
#include <string>
#include <vector>

namespace collision_audit
{

struct BoxSpec
{
  std::string group;                 // object id the box belongs to (the name reported in a collision pair)
  Eigen::Vector3d center;
  Eigen::Matrix3d rotation;          // columns: box x, y, z axes in the world frame
  Eigen::Vector3d size;              // full extents along the box axes
};

// Throws std::runtime_error when the JSON has no usable `walls`.
std::vector<BoxSpec> boxesFromWallScene(const std::string & json_text, double thickness_m = 0.1);

// Voxel boxes (cube side `resolution_m`) from an ASCII pcd (x y z in the first three fields); `max_boxes` guards memory.
std::vector<BoxSpec> boxesFromAsciiPcd(std::istream & in, double resolution_m, std::size_t max_boxes = 400000);

}  // namespace collision_audit
