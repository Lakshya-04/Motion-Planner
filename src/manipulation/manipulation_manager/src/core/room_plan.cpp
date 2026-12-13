#include "manipulation_manager/core/room_plan.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace manipulation_manager
{

namespace
{

core_types::Pose parsePose(const nlohmann::json & p)
{
  core_types::Pose pose;
  pose.x = p.at("position").at("x").get<double>();
  pose.y = p.at("position").at("y").get<double>();
  pose.z = p.at("position").at("z").get<double>();
  pose.qx = p.at("orientation").at("x").get<double>();
  pose.qy = p.at("orientation").at("y").get<double>();
  pose.qz = p.at("orientation").at("z").get<double>();
  pose.qw = p.at("orientation").at("w").get<double>();
  return pose;
}

// A ceiling stroke is horizontal: each plan segment is one column, its poses resampled along the polyline at z_step_m
// (the step of the wall columns, here along the stroke), orientation and height of the first pose of each leg.
std::vector<CoverageSegmentIntent> buildCeilingStrokes(const RawCoveragePlan & plan, const CoverageIntentOptions & opt)
{
  if (plan.segments.empty()) {
    throw std::runtime_error("room plan: a ceiling plan needs its strokes (segments)");
  }
  const double step = std::max(opt.z_step_m, 1e-3);
  std::vector<CoverageSegmentIntent> out;
  for (const auto & sg : plan.segments) {
    CoverageSegmentIntent in;
    in.mode_hint = "cartesian";
    in.requires_contact = true;
    in.requires_retraction = true;
    in.target_eef_speed = opt.target_eef_speed;
    for (size_t i = sg.start_index; i <= sg.end_index; ++i) {
      const auto & b = plan.poses[i];
      if (in.poses.empty()) {
        in.poses.push_back(b);
        continue;
      }
      const auto a = in.poses.back();
      const double len = std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z));
      const size_t n = static_cast<size_t>(std::ceil(len / step));
      for (size_t k = 1; k <= n; ++k) {
        core_types::Pose p = a;
        const double t = static_cast<double>(k) / static_cast<double>(n);
        p.x = a.x + (b.x - a.x) * t;
        p.y = a.y + (b.y - a.y) * t;
        p.z = a.z + (b.z - a.z) * t;
        in.poses.push_back(p);
      }
    }
    if (in.poses.size() == 1) {   // a one-cell stroke: a short stroke around the point, as the wall columns do
      auto p = in.poses.front();
      p.x -= 0.01;
      in.poses.front() = p;
      p.x += 0.02;
      in.poses.push_back(p);
    }
    out.push_back(std::move(in));
  }
  return out;
}

}  // namespace

RoomPlan parseRoomPlan(const std::string & json_text)
{
  nlohmann::json doc;
  try {
    doc = nlohmann::json::parse(json_text);
  } catch (const nlohmann::json::exception & e) {
    throw std::runtime_error(std::string("room plan: not JSON: ") + e.what());
  }
  RoomPlan plan;
  try {
    if (doc.value("format", std::string()) != "room_plan/1") {
      throw std::runtime_error("room plan: format is not room_plan/1");
    }
    plan.frame_id = doc.value("frame_id", std::string());
    plan.success = doc.value("success", false);
    plan.message = doc.value("message", std::string());
    std::map<uint32_t, size_t> index_of;
    for (const auto & f : doc.at("faces")) {
      RoomFace face;
      face.patch_id = f.at("patch_id").get<uint32_t>();
      face.name = f.value("name", "face" + std::to_string(face.patch_id));
      face.kind = f.value("kind", std::string("wall"));
      for (size_t k = 0; k < 3; ++k) {
        face.normal[k] = f.at("normal").at(k).get<double>();
      }
      const auto & ur = f.at("u_range_m");
      const auto & vr = f.at("v_range_m");
      face.area_m2 = (ur.at(1).get<double>() - ur.at(0).get<double>()) * (vr.at(1).get<double>() - vr.at(0).get<double>());
      face.full_area_m2 = f.value("full_area_m2", face.area_m2);
      index_of[face.patch_id] = plan.faces.size();
      plan.faces.push_back(face);
    }
    if (doc.contains("accounts")) {
      for (const auto & a : doc.at("accounts")) {
        const auto it = index_of.find(a.at("patch_id").get<uint32_t>());
        if (it == index_of.end()) {
          continue;
        }
        auto & face = plan.faces[it->second];
        face.planned = a.value("planned", false);
        face.planned_percent = a.value("covered_percent", 0.0);
        face.stands = a.value("stands", static_cast<size_t>(0));
      }
    }
    for (const auto & s : doc.at("stands")) {
      RoomStandPlan st;
      st.id = s.at("id").get<size_t>();
      st.x = s.at("x").get<double>();
      st.y = s.at("y").get<double>();
      st.yaw = s.at("yaw").get<double>();
      st.corner = s.value("corner", false);
      for (const auto & sf : s.at("faces")) {
        RoomStandFace f;
        f.patch_id = sf.at("patch_id").get<uint32_t>();
        if (index_of.find(f.patch_id) == index_of.end()) {
          throw std::runtime_error("room plan: stand " + std::to_string(st.id) + " names face " +
                  std::to_string(f.patch_id) + " that the plan does not list");
        }
        const auto & cov = sf.at("coverage");
        for (const auto & p : cov.at("path").at("poses")) {
          f.plan.poses.push_back(parsePose(p));
        }
        if (cov.contains("segments")) {
          for (const auto & sg : cov.at("segments")) {
            f.plan.segments.push_back({sg.value("start_index", static_cast<size_t>(0)), sg.value("end_index", static_cast<size_t>(0))});
          }
        }
        st.faces.push_back(std::move(f));
      }
      plan.stands.push_back(std::move(st));
    }
  } catch (const nlohmann::json::exception & e) {
    throw std::runtime_error(std::string("room plan: ") + e.what());
  }
  if (plan.stands.empty()) {
    throw std::runtime_error("room plan: no stand" + (plan.message.empty() ? std::string() : " (" + plan.message + ")"));
  }
  return plan;
}

RoomPlan loadRoomPlan(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {
    throw std::runtime_error("room plan: cannot open " + path);
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return parseRoomPlan(ss.str());
}

std::vector<std::vector<core_types::Pose>> splitStroke(const std::vector<core_types::Pose> & poses, double max_len_m)
{
  std::vector<std::vector<core_types::Pose>> out;
  if (poses.empty()) {
    return out;
  }
  if (max_len_m <= 0.0 || poses.size() < 3) {
    out.push_back(poses);
    return out;
  }
  const auto dist = [](const core_types::Pose & a, const core_types::Pose & b) {
      return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
    };
  std::vector<core_types::Pose> piece{poses.front()};
  double len = 0.0;
  for (size_t i = 1; i < poses.size(); ++i) {
    const double step = dist(poses[i - 1], poses[i]);
    if (len + step > max_len_m + 1e-9 && piece.size() >= 2) {
      out.push_back(piece);                // the boundary pose starts the next piece too
      piece.assign(1, poses[i - 1]);
      len = 0.0;
    }
    piece.push_back(poses[i]);
    len += step;
  }
  if (piece.size() >= 2) {
    out.push_back(piece);
  } else if (out.empty()) {
    out.push_back(piece);
  }
  return out;
}

RoomColumns buildRoomColumns(const RoomPlan & plan, const CoverageIntentOptions & base, double max_stroke_m)
{
  std::map<uint32_t, size_t> face_index;
  for (size_t i = 0; i < plan.faces.size(); ++i) {
    face_index[plan.faces[i].patch_id] = i;
  }
  RoomColumns out;
  for (size_t s = 0; s < plan.stands.size(); ++s) {
    for (const auto & sf : plan.stands[s].faces) {
      const size_t fi = face_index.at(sf.patch_id);
      const auto & face = plan.faces[fi];
      validateCoveragePlan(sf.plan);
      CoverageIntentOptions opt = base;
      opt.wall_dir = WallDirection::from(-face.normal[0], -face.normal[1], -face.normal[2]);
      std::vector<CoverageSegmentIntent> columns;
      if (std::abs(face.normal[2]) <= 0.1) {
        columns = buildCoverageIntents(sf.plan, opt);
      } else if (face.normal[2] < -0.9 && face.kind == "ceiling") {
        columns = buildCeilingStrokes(sf.plan, opt);   // tool pointing up: wall_dir is +z
      } else {
        throw std::runtime_error(
                "room plan: face " + face.name + " is a " + face.kind + " (only walls and the ceiling are supported)");
      }
      std::vector<CoverageSegmentIntent> cut;
      for (auto & c : columns) {
        for (auto & piece : splitStroke(c.poses, max_stroke_m)) {
          CoverageSegmentIntent n = c;
          n.poses = std::move(piece);
          cut.push_back(std::move(n));
        }
      }
      columns = std::move(cut);
      for (auto & c : columns) {
        // the collision scorer parses room_<face>_column_<n>_<stage> (face_of / stage_of): n is the column id
        c.label = "room_" + face.name + "_column_" + std::to_string(out.intents.size());
        out.intents.push_back(std::move(c));
        out.stand_of.push_back(s);
        out.face_of.push_back(fi);
        out.wall_dir.push_back(opt.wall_dir);
      }
    }
  }
  return out;
}

std::string substituteStandPlaceholders(const std::string & command, size_t stand_id, uint32_t wall_id)
{
  std::string out = command;
  const auto replace = [&out](const std::string & key, const std::string & value) {
      for (size_t pos = out.find(key); pos != std::string::npos; pos = out.find(key, pos + value.size())) {
        out.replace(pos, key.size(), value);
      }
    };
  replace("{stand_id}", std::to_string(stand_id));
  replace("{wall_id}", std::to_string(wall_id));
  return out;
}

RoomCoverageSummary summarizeRoomCoverage(
  const RoomPlan & plan, const RoomColumns & columns, const std::vector<size_t> & done,
  const std::vector<size_t> & partial, const std::vector<size_t> & failed)
{
  const std::set<size_t> d(done.begin(), done.end()), p(partial.begin(), partial.end()), f(failed.begin(), failed.end());
  RoomCoverageSummary out;
  std::vector<double> strokes(plan.faces.size(), 0.0), strokes_done(plan.faces.size(), 0.0);
  out.faces.resize(plan.faces.size());
  for (size_t i = 0; i < plan.faces.size(); ++i) {
    out.faces[i].patch_id = plan.faces[i].patch_id;
    out.faces[i].name = plan.faces[i].name;
    out.faces[i].kind = plan.faces[i].kind;
    out.faces[i].area_m2 = plan.faces[i].area_m2;
    out.faces[i].full_area_m2 = plan.faces[i].full_area_m2;
    out.faces[i].planned_percent = plan.faces[i].planned_percent;
  }
  for (size_t c = 0; c < columns.intents.size(); ++c) {
    auto & fc = out.faces[columns.face_of[c]];
    const double w = static_cast<double>(columns.intents[c].poses.size());
    ++fc.columns_total;
    strokes[columns.face_of[c]] += w;
    if (d.count(c)) {
      ++fc.columns_done;
      strokes_done[columns.face_of[c]] += w;
    } else if (p.count(c)) {
      ++fc.columns_partial;
    } else if (f.count(c)) {
      ++fc.columns_failed;
    }
  }
  double area = 0.0, weighted = 0.0, full_area = 0.0, weighted_full = 0.0;
  bool first = true;
  for (size_t i = 0; i < out.faces.size(); ++i) {
    auto & fc = out.faces[i];
    fc.executed_share = strokes[i] > 0.0 ? strokes_done[i] / strokes[i] : 0.0;
    fc.coverage_percent = fc.planned_percent * fc.executed_share;
    area += fc.area_m2;
    weighted += fc.coverage_percent * fc.area_m2;
    fc.coverage_of_full_face_percent = fc.full_area_m2 > 0.0 ? fc.coverage_percent * fc.area_m2 / fc.full_area_m2 : 0.0;
    full_area += fc.full_area_m2;
    weighted_full += fc.coverage_percent * fc.area_m2;
    out.min_face_percent = first ? fc.coverage_percent : std::min(out.min_face_percent, fc.coverage_percent);
    first = false;
  }
  out.total_percent = area > 0.0 ? weighted / area : 0.0;
  out.total_of_full_faces_percent = full_area > 0.0 ? weighted_full / full_area : 0.0;
  return out;
}

nlohmann::json roomCoverageToJson(const RoomCoverageSummary & s, const RoomPlan & plan)
{
  nlohmann::json faces = nlohmann::json::array();
  for (const auto & f : s.faces) {
    faces.push_back({{"patch_id", f.patch_id}, {"name", f.name}, {"kind", f.kind}, {"area_m2", f.area_m2}, {"full_area_m2", f.full_area_m2},
        {"planned_percent", f.planned_percent}, {"columns_total", f.columns_total}, {"columns_done", f.columns_done},
        {"columns_partial", f.columns_partial}, {"columns_failed", f.columns_failed},
        {"executed_share", f.executed_share}, {"coverage_percent", f.coverage_percent},
        {"coverage_of_full_face_percent", f.coverage_of_full_face_percent}});
  }
  return {{"basis", "planned face coverage scaled by the share of its strokes whose columns are done (not measured)"},
    {"plan_success", plan.success}, {"stands", plan.stands.size()}, {"faces", faces},
    {"coverage_total_percent", s.total_percent}, {"coverage_total_of_full_faces_percent", s.total_of_full_faces_percent}, {"coverage_min_face_percent", s.min_face_percent}};
}

}  // namespace manipulation_manager
