#include "collision_audit/report.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <nlohmann/json.hpp>

namespace collision_audit
{

std::string pairKey(const std::string & a, const std::string & b)
{
  return a <= b ? a + " <-> " + b : b + " <-> " + a;
}

Auditor::Auditor(AuditConfig cfg, SegmentTable table, bool have_wall_clock, double wall_start)
: cfg_(std::move(cfg)), table_(std::move(table)), have_wall_(have_wall_clock), wall_start_(wall_start) {}

void Auditor::feed(double t, const std::vector<ContactObs> & contacts, bool recorded)
{
  if (recorded) { ++sum_.checked_states; } else { ++sum_.interpolated_states; }
  const double wall = have_wall_ ? wall_start_ + t : std::numeric_limits<double>::quiet_NaN();
  std::map<std::string, std::pair<std::string, double>> now;   // pair -> (type, depth)
  for (const auto & c : contacts) {
    std::string type;
    if (!c.a_is_object && !c.b_is_object) {
      type = "self";
    } else if (c.a_is_object && c.b_is_object) {
      continue;   // two scene objects never collide with each other by themselves
    } else {
      const std::string & link = c.a_is_object ? c.b : c.a;
      const std::string & obj = c.a_is_object ? c.a : c.b;
      if (cfg_.tool_links.count(link)) {
        if (have_wall_ && table_.allowsToolContact(wall, obj)) {
          ++sum_.allowed_state_contacts;
          continue;
        }
        bool in_window = false;
        if (have_wall_) {
          for (const auto & w : table_.windows) {
            in_window = in_window || (wall >= w.start - table_.margin_s && wall <= w.end + table_.margin_s);
          }
        }
        type = in_window ? "tool_non_target" : "tool_target_outside_stage";
      } else {
        type = "link_world";
      }
    }
    auto key = pairKey(c.a, c.b);
    auto it = now.find(key);
    if (it == now.end()) { now[key] = {type, c.depth}; } else { it->second.second = std::max(it->second.second, c.depth); }
  }
  std::set<std::string> cur;
  for (const auto & [key, td] : now) {
    cur.insert(key);
    auto o = open_.find(key);
    if (o != open_.end() && seen_this_.count(key)) {
      Event & e = sum_.events[o->second.index];
      e.depth = std::max(e.depth, td.second);
      e.duration_s = t - e.t;
      o->second.last_t = t;
    } else {
      Event e;
      e.t = t;
      e.wall_t = wall;
      e.pair = key;
      e.type = td.first;
      e.depth = td.second;
      e.segment = have_wall_ ? table_.segmentAt(wall) : std::string("unknown");
      sum_.events.push_back(e);
      open_[key] = {sum_.events.size() - 1, t};
    }
  }
  seen_this_ = cur;
  prev_t_ = t;
}

Auditor::Summary Auditor::finish() { return sum_; }

std::string buildReportJson(const Auditor::Summary & s, const AuditConfig & cfg, const ReportMeta & m)
{
  using nlohmann::json;
  json j;
  j["schema"] = "collision_audit/1";
  j["count"] = s.events.size();
  json ev = json::array();
  std::map<std::string, int> by_pair, by_seg;
  double max_depth = 0.0;
  for (const auto & e : s.events) {
    json x;
    x["t"] = e.t;
    x["wall_t"] = std::isfinite(e.wall_t) ? json(e.wall_t) : json(nullptr);
    x["pair"] = e.pair;
    x["type"] = e.type;
    x["depth"] = e.depth;
    x["duration_s"] = e.duration_s;
    x["segment"] = e.segment;
    ev.push_back(x);
    ++by_pair[e.pair];
    ++by_seg[e.segment];
    max_depth = std::max(max_depth, e.depth);
  }
  j["events"] = ev;
  j["checked_states"] = s.checked_states;
  j["interpolated_states"] = s.interpolated_states;
  j["model"] = cfg.model;
  j["passed"] = s.events.empty();
  j["verified"] = m.unverified_reasons.empty();
  j["unverified_reasons"] = m.unverified_reasons;
  j["by_pair"] = by_pair;
  j["by_segment"] = by_seg;
  j["max_depth_m"] = max_depth;
  j["allowed_tool_contact_states"] = s.allowed_state_contacts;
  j["skipped_states"] = m.skipped_states;
  j["capped_gaps"] = m.capped_gaps;
  j["padding_m"] = m.padding_m;
  j["max_tcp_step_m"] = m.max_tcp_step_m;
  j["max_joint_step_rad"] = m.max_joint_step_rad;
  j["base_pose_source"] = m.base_pose_source;
  j["robot_description"] = m.robot_description;
  j["scene"] = m.scene_description;
  j["unknown_joints"] = m.unknown_joints;
  j["unset_joints"] = m.unset_joints;
  j["notes"] = m.notes;
  return j.dump(2);
}

}  // namespace collision_audit
