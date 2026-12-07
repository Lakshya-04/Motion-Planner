// Joint-state log of a run (ROS-free): the CSV sim_gazebo/scripts/joint_track_log.py writes, and the one
// scripts/collision_audit.py makes from a MuJoCo run_film.npz.
//
//   t,<joint names...>[,base_x,base_y,base_yaw]      one row per recorded state, t in seconds
//   FILE.start.json  {"wall_start": wall clock of t = 0}   (same sidecar convention as run.csv.start.json)
//
// The base columns are the base_footprint pose in the world frame of the scene (odom); rows with a nan joint value
// are skipped and counted, rows with a nan base pose keep the last good one.
#pragma once

#include <istream>
#include <optional>
#include <string>
#include <vector>

namespace collision_audit
{

struct JointSample
{
  double t = 0.0;
  std::vector<double> q;      // one value per JointLog::names
  double base_x = 0.0, base_y = 0.0, base_yaw = 0.0;
};

struct JointLog
{
  std::vector<std::string> names;
  std::vector<JointSample> samples;
  bool has_base = false;      // base_x/base_y/base_yaw columns present with at least one finite row
  std::optional<double> wall_start;
  int skipped_rows = 0;       // rows dropped (nan joint value, malformed, time going backwards)
};

// Throws std::runtime_error on a missing/duplicate header or no `t` column.
JointLog parseJointLogCsv(std::istream & in);

// {"wall_start": x}; nullopt when absent or malformed.
std::optional<double> parseStartJson(const std::string & text);

}  // namespace collision_audit
