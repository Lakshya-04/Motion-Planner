// Manager segments and the contact-stage windows (ROS-free). The segments and windows are produced by
// sim_mujoco/collision_score.py (parse_manager_log, stage_windows) so there is one definition of the allowed rule;
// scripts/collision_audit.py writes them to a JSON the audit reads:
//   {"segments":[{"label","stage","face"|null,"t_start","t_end"}], "windows":[{"start","end","target"|null}],
//    "margin_s": 1.0}
// All times are wall seconds (the manager log clock).
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace collision_audit
{

struct Segment
{
  std::string label, stage;
  std::string face;           // room face named in the label, or empty
  double t_start = 0.0, t_end = 0.0;
};

struct Window
{
  double start = 0.0, end = 0.0;
  std::string target;         // regex on the scene object's name the pad may touch; empty = target unknown
};

struct SegmentTable
{
  std::vector<Segment> segments;
  std::vector<Window> windows;
  double margin_s = 1.0;

  // Label of the narrowest segment containing wall time t, "between_segments" when none (collision_score._segment_of).
  std::string segmentAt(double wall_t) const;
  // The tool pad may touch `object` at wall time t (inside a window +- margin and the object matches its target).
  bool allowsToolContact(double wall_t, const std::string & object) const;
};

SegmentTable parseSegmentsJson(const std::string & text);   // throws std::runtime_error

}  // namespace collision_audit
