// room_plan_tool: plan the coverage of every face of a room scene and write room_plan.json (see
// room_plan_io.hpp). ROS-free; the Gazebo and MuJoCo room passes call it before the manager starts.
//   room_plan_tool --scene room_scene.json --out room_plan.json [--include-ceiling]
//       [--z-band LO HI] [--start X Y] [--arm-reach 1.3] [--lift-min 0] [--lift-max 1.5] [--mount-z 1.17]
//       [--footprint 0.55] [--clearance 0.10] [--stand-distance D] [--no-corners] [--ceiling-gap 0.5] [--required-percent 99.9]
//       [--swath 0.14] [--overlap 15] [--tool-yaw -90] [--resolution 0.01] [--pad 0.065]
// Exit code 0 = every face planned, 1 = plan written but not complete (the accounts say which face), 2 = bad input.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <string>

#include "coverage_planner/core/room_plan_io.hpp"

int main(int argc, char ** argv)
{
  using namespace coverage_planner;  // NOLINT
  std::map<std::string, std::vector<double>> num;
  std::map<std::string, std::string> str;
  bool ceiling = false, corners = true;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if (k == "--include-ceiling") {ceiling = true; continue;}
    if (k == "--no-corners") {corners = false; continue;}
    if (k == "--scene" || k == "--out") {
      if (i + 1 >= argc) {std::cerr << "room_plan_tool: " << k << " needs a value\n"; return 2;}
      str[k] = argv[++i];
      continue;
    }
    const int n = (k == "--z-band" || k == "--start") ? 2 : 1;
    if (k.rfind("--", 0) != 0 || i + n >= argc) {
      std::cerr << "usage: room_plan_tool --scene room_scene.json --out room_plan.json [options]\n";
      return 2;
    }
    try {
      for (int j = 0; j < n; ++j) {num[k].push_back(std::stod(argv[++i]));}
    } catch (const std::exception &) {
      std::cerr << "room_plan_tool: bad number for " << k << "\n";
      return 2;
    }
  }
  const auto get = [&](const std::string & k, double d) {return num.count(k) ? num[k][0] : d;};
  try {
    if (!str.count("--scene") || !str.count("--out")) {
      throw std::runtime_error("--scene and --out are required");
    }
    auto scene = loadRoomScene(str["--scene"], ceiling);
    RoomPlanMeta meta;
    meta.scene_path = str["--scene"];
    meta.pad_depth_m = get("--pad", 0.0);
    if (num.count("--z-band")) {
      meta.band = true;
      meta.z_lo = num["--z-band"][0];
      meta.z_hi = num["--z-band"][1];
      clipWallsToBand(scene, meta.z_lo, meta.z_hi);
    }

    ToolCoverageProfile tool;
    tool.name = "room_contact";
    tool.task.contact = true;
    tool.task.standoff_m = 0.0;
    tool.task.tool_frame_yaw_deg = get("--tool-yaw", -90.0);
    tool.coverage.swath_m = get("--swath", 0.14);
    tool.coverage.overlap_pct = get("--overlap", 15.0);
    tool.coverage.sweep_direction = "vertical";
    tool.coverage.obstacle_inflation_radius_m = 0.0;
    tool.coverage.passes = {PassVariant{}};

    RoomCoverageOptions o;
    o.reach.arm_reach_m = get("--arm-reach", 1.3);
    o.reach.lift_min_m = get("--lift-min", 0.0);
    o.reach.lift_max_m = get("--lift-max", 1.5);
    o.reach.arm_mount_offset_z = get("--mount-z", 1.17);
    o.reach.lift_max_m = get("--lift-max", 1.5);
    // With a ceiling in the plan the shoulder must stay `--ceiling-gap` m below the ceiling plane (the arm folded up
    // above it needs room): the lift stroke is cut so that shoulder height = lift + mount-z stays under it. Applies to
    // every face (one reach model for the room), so the walls' highest strokes are planned with the cut lift too.
    if (ceiling) {
      for (const auto & p : scene.patches) {
        if (p.kind == SurfaceKind::kCeiling) {
          const double cap = p.origin.z() - get("--ceiling-gap", 0.5) - o.reach.arm_mount_offset_z;
          o.reach.lift_max_m = std::min(o.reach.lift_max_m, cap);
        }
      }
      if (o.reach.lift_max_m < o.reach.lift_min_m) {
        throw std::runtime_error("the ceiling gap leaves no lift travel");
      }
    }
    o.reach.footprint_radius_m = get("--footprint", 0.55);
    // the plan's planes lie `pad` behind the physical faces, so the base keeps that much more to them
    o.reach.wall_clearance_m = get("--clearance", 0.10) + meta.pad_depth_m;
    o.coverage.resolution = get("--resolution", 0.01);
    o.required_coverage_percent = get("--required-percent", o.required_coverage_percent);
    o.stand_distance_m = get("--stand-distance", -1.0);
    o.use_corner_stands = corners;
    if (num.count("--start")) {
      o.use_start = true;
      o.start_xy = Eigen::Vector2d(num["--start"][0], num["--start"][1]);
    }

    const auto plan = planRoomCoverage(scene.patches, tool, o);
    const auto problems = plan.stands.empty() ? std::vector<std::string>{} :
      checkRoomPlan(plan, scene.patches, tool, o);
    auto doc = roomPlanToJson(plan, scene, meta);
    doc["check"] = problems;
    doc["reach"] = {{"arm_reach_m", o.reach.arm_reach_m}, {"lift_min_m", o.reach.lift_min_m},
      {"lift_max_m", o.reach.lift_max_m}, {"arm_mount_offset_z", o.reach.arm_mount_offset_z},
      {"footprint_radius_m", o.reach.footprint_radius_m}, {"wall_clearance_m", o.reach.wall_clearance_m}};
    std::ofstream f(str["--out"]);
    if (!f) {throw std::runtime_error("cannot write " + str["--out"]);}
    f << doc.dump(2);
    std::cout << "room plan: " << plan.stands.size() << " stand(s), min coverage "
              << plan.min_covered_percent << " %, " << (plan.success ? "complete" : "NOT complete: " + plan.message)
              << "\n";
    for (const auto & a : plan.accounts) {
      std::cout << "  face " << a.patch_id << " " << scene.faces[a.patch_index].name << ": " << a.covered_percent
                << " % in " << a.stands << " stand(s)" << (a.planned ? "" : " (not planned: " + a.message + ")") << "\n";
    }
    for (const auto & p : problems) {std::cout << "  check: " << p << "\n";}
    return plan.success && problems.empty() ? 0 : 1;
  } catch (const std::exception & e) {
    std::cerr << "room_plan_tool: " << e.what() << "\n";
    return 2;
  }
}
