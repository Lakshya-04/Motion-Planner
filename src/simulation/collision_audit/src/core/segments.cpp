#include "collision_audit/segments.hpp"

#include <nlohmann/json.hpp>
#include <regex>
#include <stdexcept>

namespace collision_audit
{

std::string SegmentTable::segmentAt(double t) const
{
  const Segment * best = nullptr;
  for (const auto & s : segments) {
    if (s.t_start <= t && t <= s.t_end && (!best || s.t_end - s.t_start < best->t_end - best->t_start)) { best = &s; }
  }
  return best ? best->label : std::string("between_segments");
}

bool SegmentTable::allowsToolContact(double t, const std::string & object) const
{
  for (const auto & w : windows) {
    if (t < w.start - margin_s || t > w.end + margin_s || w.target.empty()) { continue; }
    try {
      if (std::regex_search(object, std::regex(w.target))) { return true; }
    } catch (const std::regex_error &) {}
  }
  return false;
}

SegmentTable parseSegmentsJson(const std::string & text)
{
  SegmentTable tab;
  nlohmann::json j;
  try { j = nlohmann::json::parse(text); } catch (const std::exception & e) {
    throw std::runtime_error(std::string("segments json: ") + e.what());
  }
  tab.margin_s = j.value("margin_s", 1.0);
  for (const auto & s : j.value("segments", nlohmann::json::array())) {
    Segment g;
    g.label = s.value("label", "");
    g.stage = s.value("stage", "");
    g.face = s.contains("face") && s["face"].is_string() ? s["face"].get<std::string>() : "";
    g.t_start = s.value("t_start", 0.0);
    g.t_end = s.value("t_end", 0.0);
    tab.segments.push_back(g);
  }
  for (const auto & w : j.value("windows", nlohmann::json::array())) {
    Window x;
    x.start = w.value("start", 0.0);
    x.end = w.value("end", 0.0);
    x.target = w.contains("target") && w["target"].is_string() ? w["target"].get<std::string>() : "";
    tab.windows.push_back(x);
  }
  return tab;
}

}  // namespace collision_audit
