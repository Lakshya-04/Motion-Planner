#include "collision_audit/scene_spec.hpp"

#include <cmath>
#include <nlohmann/json.hpp>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>

namespace collision_audit
{
namespace
{
Eigen::Vector3d vec3(const nlohmann::json & j)
{
  if (!j.is_array() || j.size() != 3) { throw std::runtime_error("scene: expected a 3-vector"); }
  return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}
}  // namespace

std::vector<BoxSpec> boxesFromWallScene(const std::string & text, double thickness)
{
  nlohmann::json j;
  try { j = nlohmann::json::parse(text); } catch (const std::exception & e) {
    throw std::runtime_error(std::string("wall scene: ") + e.what());
  }
  if (!j.contains("walls") || !j["walls"].is_array() || j["walls"].empty()) {
    throw std::runtime_error("wall scene: no walls");
  }
  std::vector<BoxSpec> out;
  for (const auto & w : j["walls"]) {
    Eigen::Vector3d o = vec3(w.at("origin_xyz")), u = vec3(w.at("basis_u")).normalized(),
      v = vec3(w.at("basis_v")).normalized(), n = vec3(w.at("normal_outward")).normalized();
    auto ur = w.at("u_range_m"), vr = w.at("v_range_m");
    double u0 = ur[0], u1 = ur[1], v0 = vr[0], v1 = vr[1];
    BoxSpec b;
    b.group = w.contains("name") && w["name"].is_string() ? "room_" + w["name"].get<std::string>() :
      "wall_" + std::to_string(w.value("id", static_cast<int>(out.size())));
    // The solid is behind the face (the normal points to the tool side): centre half a thickness against the normal.
    b.center = o + 0.5 * (u0 + u1) * u + 0.5 * (v0 + v1) * v - 0.5 * thickness * n;
    b.rotation.col(0) = u;
    b.rotation.col(1) = v;
    b.rotation.col(2) = u.cross(v).normalized();
    b.size = {std::abs(u1 - u0), std::abs(v1 - v0), thickness};
    out.push_back(b);
  }
  return out;
}

std::vector<BoxSpec> boxesFromAsciiPcd(std::istream & in, double res, std::size_t max_boxes)
{
  std::string line;
  bool data = false, ascii = false;
  while (!data && std::getline(in, line)) {
    if (line.rfind("DATA", 0) == 0) {
      ascii = line.find("ascii") != std::string::npos;
      data = true;
    }
  }
  if (!data || !ascii) { throw std::runtime_error("pcd: only DATA ascii is supported"); }
  std::set<std::tuple<long, long, long>> cells;
  while (std::getline(in, line)) {
    std::istringstream ss(line);
    double x, y, z;
    if (!(ss >> x >> y >> z) || !std::isfinite(x + y + z)) { continue; }
    cells.emplace(std::lround(std::floor(x / res)), std::lround(std::floor(y / res)), std::lround(std::floor(z / res)));
    if (cells.size() > max_boxes) { throw std::runtime_error("pcd: more than max_boxes voxels, raise the resolution"); }
  }
  std::vector<BoxSpec> out;
  for (const auto & c : cells) {
    BoxSpec b;
    b.group = "scene_cloud";
    b.center = {(std::get<0>(c) + 0.5) * res, (std::get<1>(c) + 0.5) * res, (std::get<2>(c) + 0.5) * res};
    b.rotation.setIdentity();
    b.size = {res, res, res};
    out.push_back(b);
  }
  return out;
}

}  // namespace collision_audit
