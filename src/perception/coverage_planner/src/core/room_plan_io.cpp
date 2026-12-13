#include "coverage_planner/core/room_plan_io.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <stdexcept>

namespace coverage_planner
{

namespace
{

Eigen::Vector3d vec3(const nlohmann::json & a)
{
  return Eigen::Vector3d(a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>());
}

nlohmann::json arr3(const Eigen::Vector3d & v)
{
  return nlohmann::json::array({v.x(), v.y(), v.z()});
}

}  // namespace

RoomScene loadRoomScene(const std::string & json_path, bool include_ceiling)
{
  std::ifstream file(json_path);
  if (!file) {
    throw std::runtime_error("room scene: cannot open " + json_path);
  }
  nlohmann::json doc;
  try {
    file >> doc;
  } catch (const nlohmann::json::exception & e) {
    throw std::runtime_error("room scene: cannot parse " + json_path + ": " + e.what());
  }
  RoomScene scene;
  try {
    scene.frame_id = doc.value("frame_id", std::string("odom"));
    for (const auto & w : doc.at("walls")) {
      const std::string kind = w.value("kind", std::string("wall"));
      if (!include_ceiling && kind != "wall") {
        continue;
      }
      SurfacePatch p;
      p.id = w.at("id").get<uint32_t>();
      p.frame_id = scene.frame_id;
      p.origin = vec3(w.at("origin_xyz"));
      p.u = vec3(w.at("basis_u")).normalized();
      p.v = vec3(w.at("basis_v")).normalized();
      p.normal = vec3(w.at("normal_outward")).normalized();
      p.u_min = w.at("u_range_m").at(0).get<double>();
      p.u_max = w.at("u_range_m").at(1).get<double>();
      p.v_min = w.at("v_range_m").at(0).get<double>();
      p.v_max = w.at("v_range_m").at(1).get<double>();
      p.kind = kind == "ceiling" ? SurfaceKind::kCeiling :
        kind == "floor" ? SurfaceKind::kFloor : SurfaceKind::kWall;
      scene.patches.push_back(p);
      scene.faces.push_back({p.id, w.value("name", "face" + std::to_string(p.id))});
    }
  } catch (const nlohmann::json::exception & e) {
    throw std::runtime_error("room scene: " + json_path + " is not a room scene: " + e.what());
  }
  if (scene.patches.empty()) {
    throw std::runtime_error("room scene: no face in " + json_path);
  }
  return scene;
}

void clipWallsToBand(RoomScene & scene, double z_lo, double z_hi)
{
  if (!(z_hi > z_lo)) {
    throw std::invalid_argument("clipWallsToBand: z_hi must be above z_lo");
  }
  if (scene.full_area_m2.empty()) {
    for (const auto & p : scene.patches) {
      scene.full_area_m2.push_back(p.width() * p.height());
    }
  }
  for (auto & p : scene.patches) {
    if (p.kind != SurfaceKind::kWall) {
      continue;
    }
    const double dz = p.v.z();   // world z = origin.z + v * dz along the patch's v axis
    if (std::abs(dz) < 0.9) {
      throw std::invalid_argument("clipWallsToBand: a wall whose v axis is not vertical");
    }
    // v range whose z lies in the band
    const double va = (z_lo - p.origin.z()) / dz;
    const double vb = (z_hi - p.origin.z()) / dz;
    const double lo = std::max(p.v_min, std::min(va, vb));
    const double hi = std::min(p.v_max, std::max(va, vb));
    if (!(hi > lo)) {
      throw std::invalid_argument("clipWallsToBand: wall " + std::to_string(p.id) + " lies outside the band");
    }
    p.v_min = lo;
    p.v_max = hi;
  }
}

nlohmann::json roomPlanToJson(
  const RoomCoveragePlan & plan, const RoomScene & scene, const RoomPlanMeta & meta)
{
  nlohmann::json out;
  out["format"] = "room_plan/1";
  out["frame_id"] = scene.frame_id;
  out["success"] = plan.success;
  out["message"] = plan.message;
  out["scene"] = meta.scene_path;
  out["pad_depth_m"] = meta.pad_depth_m;
  if (meta.band) {
    out["z_band_m"] = nlohmann::json::array({meta.z_lo, meta.z_hi});
  }
  out["min_covered_percent"] = plan.min_covered_percent;
  out["mean_covered_percent"] = plan.mean_covered_percent;
  out["path_length_m"] = plan.path_length_m;

  nlohmann::json faces = nlohmann::json::array();
  for (size_t i = 0; i < scene.patches.size(); ++i) {
    const auto & p = scene.patches[i];
    faces.push_back({{"patch_id", p.id}, {"name", scene.faces[i].name}, {"kind", surfaceKindName(p.kind)},
        {"normal", arr3(p.normal)}, {"origin", arr3(p.origin)}, {"u", arr3(p.u)}, {"v", arr3(p.v)},
        {"u_range_m", {p.u_min, p.u_max}}, {"v_range_m", {p.v_min, p.v_max}},
        {"full_area_m2", i < scene.full_area_m2.size() ? scene.full_area_m2[i] : p.width() * p.height()}});
  }
  out["faces"] = faces;

  nlohmann::json stands = nlohmann::json::array();
  for (size_t s = 0; s < plan.stands.size(); ++s) {
    const auto & st = plan.stands[s];
    nlohmann::json js = {{"id", s}, {"x", st.xy.x()}, {"y", st.xy.y()}, {"yaw", st.yaw}, {"corner", st.corner}};
    // the columns of one patch at this stand are one entry, in the order they were planned
    std::vector<size_t> order;
    std::map<size_t, nlohmann::json> by_patch;
    for (const auto & c : st.columns) {
      if (!c.coverage.success) {
        continue;
      }
      auto it = by_patch.find(c.patch_index);
      if (it == by_patch.end()) {
        const auto & p = scene.patches[c.patch_index];
        order.push_back(c.patch_index);
        it = by_patch.emplace(
          c.patch_index, nlohmann::json{{"patch_id", p.id}, {"name", scene.faces[c.patch_index].name},
            {"kind", surfaceKindName(p.kind)}, {"normal", arr3(p.normal)},
            {"columns", nlohmann::json::array()},
            {"coverage", {{"path", {{"poses", nlohmann::json::array()}}}, {"segments", nlohmann::json::array()}}}}).first;
      }
      auto & e = it->second;
      e["columns"].push_back({{"u_min", c.u_min}, {"u_max", c.u_max}, {"v_min", c.v_min}, {"v_max", c.v_max}});
      auto & poses = e["coverage"]["path"]["poses"];
      const size_t base = poses.size();
      for (const auto & ps : c.coverage.final_plan.path.poses) {
        poses.push_back({{"position", {{"x", ps.pose.position.x}, {"y", ps.pose.position.y}, {"z", ps.pose.position.z}}},
            {"orientation", {{"x", ps.pose.orientation.x}, {"y", ps.pose.orientation.y},
              {"z", ps.pose.orientation.z}, {"w", ps.pose.orientation.w}}}});
      }
      for (const auto & sg : c.coverage.final_plan.segments) {
        e["coverage"]["segments"].push_back(
          {{"start_index", base + sg.start_index}, {"end_index", base + sg.end_index}});
      }
    }
    js["faces"] = nlohmann::json::array();
    for (const size_t k : order) {
      js["faces"].push_back(by_patch[k]);
    }
    stands.push_back(js);
  }
  out["stands"] = stands;

  nlohmann::json accounts = nlohmann::json::array();
  for (size_t i = 0; i < plan.accounts.size(); ++i) {
    const auto & a = plan.accounts[i];
    accounts.push_back({{"patch_id", a.patch_id}, {"name", scene.faces[a.patch_index].name},
        {"kind", surfaceKindName(a.kind)}, {"planned", a.planned}, {"target_cells", a.target_cells},
        {"covered_cells", a.covered_cells}, {"covered_percent", a.covered_percent},
        {"unowned_cells", a.unowned_cells}, {"multiply_owned_cells", a.multiply_owned_cells},
        {"stands", a.stands}, {"message", a.message}});
  }
  out["accounts"] = accounts;
  return out;
}

}  // namespace coverage_planner
