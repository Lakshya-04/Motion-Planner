#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <array>
#include <fstream>
#include <set>

#include "coverage_planner/core/room_plan_io.hpp"

using namespace coverage_planner;  // NOLINT

namespace
{
constexpr double kL = 4.0, kW = 3.0, kH = 2.6;

// room_scene.json of a kL x kW x kH room centred on the origin, written like scenario_sync.room does (normals
// into the room, u = normal x up, v = -z, origin at the top centre of the face), plus a ceiling.
std::string writeScene(const std::string & name)
{
  using J = nlohmann::json;
  struct F {const char * n; std::array<double, 3> o, nn; double ulen;};
  const F f[4] = {
    {"east", {kL / 2, 0, kH}, {-1, 0, 0}, kW}, {"north", {0, kW / 2, kH}, {0, -1, 0}, kL},
    {"west", {-kL / 2, 0, kH}, {1, 0, 0}, kW}, {"south", {0, -kW / 2, kH}, {0, 1, 0}, kL}};
  J walls = J::array();
  for (int i = 0; i < 4; ++i) {
    const double ux = f[i].nn[1] * 1.0, uy = -f[i].nn[0] * 1.0;   // n x up = (ny, -nx, 0)
    walls.push_back({{"id", i}, {"name", f[i].n}, {"kind", "wall"}, {"origin_xyz", f[i].o},
        {"basis_u", {ux, uy, 0.0}}, {"basis_v", {0.0, 0.0, -1.0}}, {"normal_outward", f[i].nn},
        {"u_range_m", {-f[i].ulen / 2, f[i].ulen / 2}}, {"v_range_m", {0.0, kH}}});
  }
  walls.push_back({{"id", 4}, {"name", "ceiling"}, {"kind", "ceiling"}, {"origin_xyz", {0, 0, kH}},
      {"basis_u", {1, 0, 0}}, {"basis_v", {0, -1, 0}}, {"normal_outward", {0, 0, -1}},
      {"u_range_m", {-kL / 2, kL / 2}}, {"v_range_m", {-kW / 2, kW / 2}}});
  const std::string path = std::string(::testing::TempDir()) + name;
  std::ofstream(path) << J{{"frame_id", "odom"}, {"walls", walls}, {"obstacles", J::array()}}.dump();
  return path;
}

ToolCoverageProfile tool()
{
  ToolCoverageProfile t;
  t.task.contact = true;
  t.coverage.swath_m = 0.3;
  t.coverage.overlap_pct = 20.0;
  t.coverage.sweep_direction = "vertical";
  t.coverage.obstacle_inflation_radius_m = 0.0;
  t.coverage.passes = {PassVariant{}};
  return t;
}

RoomCoverageOptions options()
{
  RoomCoverageOptions o;
  o.reach.arm_reach_m = 1.3;
  o.reach.lift_max_m = 1.5;
  o.reach.arm_mount_offset_z = 1.17;
  o.coverage.resolution = 0.05;
  return o;
}
}  // namespace

TEST(RoomPlanIo, LoadsTheFourWallsAndOptionallyTheCeiling)
{
  const auto path = writeScene("room_scene_a.json");
  const auto walls = loadRoomScene(path, false);
  ASSERT_EQ(walls.patches.size(), 4U);
  EXPECT_EQ(walls.faces[1].name, "north");
  for (const auto & p : walls.patches) {
    EXPECT_EQ(p.kind, SurfaceKind::kWall);
    EXPECT_NEAR(p.u.cross(p.v).dot(p.normal), 1.0, 1e-9);
  }
  const auto all = loadRoomScene(path, true);
  ASSERT_EQ(all.patches.size(), 5U);
  EXPECT_EQ(all.patches[4].kind, SurfaceKind::kCeiling);
  EXPECT_THROW(loadRoomScene("/nonexistent/room.json", false), std::runtime_error);
}

TEST(RoomPlanIo, ClipsTheWallsToAHeightBand)
{
  auto scene = loadRoomScene(writeScene("room_scene_b.json"), false);
  clipWallsToBand(scene, 0.3, 2.3);
  for (const auto & p : scene.patches) {
    EXPECT_NEAR(p.height(), 2.0, 1e-9);
    const double z_hi = p.point(0.0, p.v_min).z(), z_lo = p.point(0.0, p.v_max).z();
    EXPECT_NEAR(z_hi, 2.3, 1e-9);
    EXPECT_NEAR(z_lo, 0.3, 1e-9);
  }
  ASSERT_EQ(scene.full_area_m2.size(), 4U);
  EXPECT_NEAR(scene.full_area_m2[0], kW * kH, 1e-9);   // the uncut east wall
  EXPECT_NEAR(scene.patches[0].width() * scene.patches[0].height(), kW * 2.0, 1e-9);
  EXPECT_NEAR(roomPlanToJson(RoomCoveragePlan{}, scene, RoomPlanMeta{}).at("faces")[0].at("full_area_m2").get<double>(), kW * kH, 1e-9);
  EXPECT_THROW(clipWallsToBand(scene, 3.0, 4.0), std::invalid_argument);
  EXPECT_THROW(clipWallsToBand(scene, 1.0, 1.0), std::invalid_argument);
}

TEST(RoomPlanIo, PlanFileHasEveryStandItsFacesAndAFullAccount)
{
  auto scene = loadRoomScene(writeScene("room_scene_c.json"), false);
  clipWallsToBand(scene, 0.3, 2.3);
  const auto plan = planRoomCoverage(scene.patches, tool(), options());
  ASSERT_TRUE(plan.success) << plan.message;
  RoomPlanMeta meta;
  meta.band = true;
  meta.z_lo = 0.3;
  meta.z_hi = 2.3;
  const auto j = roomPlanToJson(plan, scene, meta);
  EXPECT_EQ(j.at("format"), "room_plan/1");
  EXPECT_TRUE(j.at("success").get<bool>());
  ASSERT_EQ(j.at("accounts").size(), 4U);
  for (const auto & a : j.at("accounts")) {
    EXPECT_GE(a.at("covered_percent").get<double>(), 99.9) << a.at("name");
    EXPECT_EQ(a.at("unowned_cells").get<int>(), 0);
  }
  ASSERT_EQ(j.at("stands").size(), plan.stands.size());
  std::set<uint32_t> faces_seen;
  for (size_t s = 0; s < j.at("stands").size(); ++s) {
    const auto & st = j.at("stands")[s];
    EXPECT_EQ(st.at("id").get<size_t>(), s);
    ASSERT_FALSE(st.at("faces").empty());
    for (const auto & f : st.at("faces")) {
      faces_seen.insert(f.at("patch_id").get<uint32_t>());
      const auto & poses = f.at("coverage").at("path").at("poses");
      ASSERT_FALSE(poses.empty());
      const auto & n = f.at("normal");
      const auto & p0 = scene.patches[f.at("patch_id").get<size_t>()];
      for (const auto & ps : poses) {
        const Eigen::Vector3d x(ps.at("position").at("x"), ps.at("position").at("y"), ps.at("position").at("z"));
        // a contact tool's poses lie on the face plane
        EXPECT_NEAR((x - p0.origin).dot(p0.normal), 0.0, 1e-6);
        EXPECT_GE(x.z(), 0.3 - 1e-6);
        EXPECT_LE(x.z(), 2.3 + 1e-6);
      }
      for (const auto & sg : f.at("coverage").at("segments")) {
        EXPECT_LT(sg.at("end_index").get<size_t>(), poses.size());
        EXPECT_LE(sg.at("start_index").get<size_t>(), sg.at("end_index").get<size_t>());
      }
      EXPECT_NEAR(n[0].get<double>() * n[0].get<double>() + n[1].get<double>() * n[1].get<double>(), 1.0, 1e-9);
    }
  }
  EXPECT_EQ(faces_seen.size(), 4U);   // every wall is worked on from some stand
}

TEST(RoomPlanIo, CeilingStandsCarryHorizontalStrokesOnTheCeilingPlane)
{
  auto scene = loadRoomScene(writeScene("room_scene_d.json"), true);
  clipWallsToBand(scene, 0.3, 2.3);
  auto o = options();
  o.reach.lift_max_m = 1.0;   // the shoulder kept below the 2.6 m ceiling
  const auto plan = planRoomCoverage(scene.patches, tool(), o);
  ASSERT_EQ(plan.accounts.size(), 5U);
  EXPECT_TRUE(plan.accounts[4].planned) << plan.accounts[4].message;
  EXPECT_GE(plan.accounts[4].covered_percent, 99.9);
  const auto j = roomPlanToJson(plan, scene, RoomPlanMeta{});
  size_t ceiling_stands = 0;
  for (const auto & st : j.at("stands")) {
    for (const auto & f : st.at("faces")) {
      if (f.at("kind") != "ceiling") {continue;}
      ++ceiling_stands;
      EXPECT_NEAR(f.at("normal")[2].get<double>(), -1.0, 1e-9);
      for (const auto & ps : f.at("coverage").at("path").at("poses")) {
        EXPECT_NEAR(ps.at("position").at("z").get<double>(), kH, 1e-6);   // on the plane
      }
      EXPECT_FALSE(f.at("coverage").at("segments").empty());
    }
  }
  EXPECT_GE(ceiling_stands, 2U);
}

// The first Gazebo room run planned with a 0.35 m footprint disc for a 0.9 x 0.6 m box base: the front edge of the base
// stood on the wall face, inside the planning scene (a plane 3 cm in front of the face), and every plan from there
// collided. With the box's circumscribed radius (0.54 m) every corner of the box at every stand must stay clear of the
// scene planes, whatever the stand's yaw.
TEST(RoomPlanIo, BaseBoxAtEveryStandIsClearOfThePlanningSceneWalls)
{
  auto scene = loadRoomScene(writeScene("room_scene_e.json"), true);
  clipWallsToBand(scene, 0.3, 2.3);
  auto o = options();
  o.reach.lift_max_m = 1.0;
  o.reach.footprint_radius_m = 0.55;
  o.reach.wall_clearance_m = 0.10;
  const auto plan = planRoomCoverage(scene.patches, tool(), o);
  ASSERT_FALSE(plan.stands.empty());
  const double scene_x = kL / 2 - 0.03, scene_y = kW / 2 - 0.03;
  for (const auto & st : plan.stands) {
    for (const double sx : {-0.45, 0.45}) {
      for (const double sy : {-0.3, 0.3}) {
        const double x = st.xy.x() + sx * std::cos(st.yaw) - sy * std::sin(st.yaw);
        const double y = st.xy.y() + sx * std::sin(st.yaw) + sy * std::cos(st.yaw);
        EXPECT_LE(std::abs(x), scene_x - 0.02) << "stand " << st.xy.transpose() << " yaw " << st.yaw;
        EXPECT_LE(std::abs(y), scene_y - 0.02) << "stand " << st.xy.transpose() << " yaw " << st.yaw;
      }
    }
  }
}
