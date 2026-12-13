// Collision events and the audit report (ROS-free).
#pragma once

#include <map>
#include <set>
#include <string>
#include <vector>

#include "collision_audit/sampling.hpp"
#include "collision_audit/segments.hpp"

namespace collision_audit
{

// One contact the planning scene reported in one checked state. `a`/`b` are link or object names.
struct ContactObs
{
  std::string a, b;
  bool a_is_object = false, b_is_object = false;
  double depth = 0.0;
};

struct Event
{
  double t = 0.0;              // seconds in the joint log (log t) at the onset
  double wall_t = 0.0;         // wall clock of the onset, nan when the log has no wall start
  std::string pair;            // "linkA <-> linkB", sorted
  std::string type;            // self | link_world | tool_non_target | tool_target_outside_stage
  double depth = 0.0;          // deepest penetration while the event lasted (m)
  double duration_s = 0.0;
  std::string segment;         // manager segment at the onset, or between_segments / unknown
};

struct AuditConfig
{
  std::set<std::string> tool_links = {"tool_mount_link"};
  std::string model = "planning_scene_acm";
};

// Feeds checked states in time order and turns contact observations into events (one event per pair onset: a pair
// present in the previous checked state continues its event, a pair that stops and starts again is a new one).
class Auditor
{
public:
  Auditor(AuditConfig cfg, SegmentTable table, bool have_wall_clock, double wall_start);

  // One checked state at log time t (recorded or interpolated).
  void feed(double t, const std::vector<ContactObs> & contacts, bool recorded);

  struct Summary
  {
    std::vector<Event> events;
    long checked_states = 0;        // recorded states checked
    long interpolated_states = 0;   // extra states between them
    long allowed_state_contacts = 0;  // tool pad on the target inside a contact-stage window (not counted)
  };
  Summary finish();

private:
  struct Open { std::size_t index; double last_t; };
  AuditConfig cfg_;
  SegmentTable table_;
  bool have_wall_;
  double wall_start_;
  Summary sum_;
  std::map<std::string, Open> open_;
  std::set<std::string> seen_this_;
  double prev_t_ = 0.0;
};

std::string pairKey(const std::string & a, const std::string & b);

// What the report says about how the check was made.
struct ReportMeta
{
  double padding_m = 0.0;
  double max_tcp_step_m = 0.01;
  double max_joint_step_rad = 0.01;
  std::string base_pose_source = "log";   // log | assumed
  std::vector<std::string> unverified_reasons;   // filled by the caller; verified = empty
  std::vector<std::string> notes;
  std::string robot_description;          // free text: urdf/srdf the model came from (file names only)
  std::string scene_description;
  long skipped_states = 0;
  long capped_gaps = 0;                   // gaps whose interpolation hit the substep cap
  std::vector<std::string> unknown_joints;   // in the log, not in the model
  std::vector<std::string> unset_joints;     // in the model's moving joints, not in the log
};

// collision_audit.json: {schema, count, events[{t, pair, depth, segment, ...}], checked_states, model, passed, ...}
// `count` is the number of events; `passed` is count == 0 (verified is separate, see unverified_reasons).
std::string buildReportJson(const Auditor::Summary & s, const AuditConfig & cfg, const ReportMeta & meta);

}  // namespace collision_audit
