#include <gtest/gtest.h>

#include <cmath>
#include <set>

#include "manipulation_manager/core/mission_verify.hpp"
#include "manipulation_manager/core/room_plan.hpp"

using namespace manipulation_manager;  // NOLINT
using J = nlohmann::json;

namespace
{
// A strip of poses on x = wall_x (east wall, normal -x) at the given y values, z 1.0 and 1.3 each.
J faceCoverage(const std::vector<double> & ys, double plane_x, bool along_x = false)
{
  J poses = J::array(), segs = J::array();
  size_t i = 0;
  for (const double c : ys) {
    for (const double z : {1.0, 1.3}) {
      const double x = along_x ? c : plane_x, y = along_x ? plane_x : c;
      poses.push_back({{"position", {{"x", x}, {"y", y}, {"z", z}}}, {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}, {"w", 1.0}}}});
    }
    segs.push_back({{"start_index", i}, {"end_index", i + 1}});
    i += 2;
  }
  return {{"path", {{"poses", poses}}}, {"segments", segs}};
}

J roomPlanJson()
{
  J faces = J::array({
    {{"patch_id", 0}, {"name", "east"}, {"kind", "wall"}, {"normal", {-1.0, 0.0, 0.0}}, {"u_range_m", {-1.5, 1.5}}, {"v_range_m", {0.0, 2.0}}},
    {{"patch_id", 1}, {"name", "north"}, {"kind", "wall"}, {"normal", {0.0, -1.0, 0.0}}, {"u_range_m", {-2.0, 2.0}}, {"v_range_m", {0.0, 2.0}}}});
  J stands = J::array({
    {{"id", 0}, {"x", 1.0}, {"y", 0.0}, {"yaw", 0.0}, {"corner", false},
      {"faces", J::array({{{"patch_id", 0}, {"coverage", faceCoverage({-0.2, 0.0, 0.2}, 2.065)}}})}},
    {{"id", 1}, {"x", 1.4}, {"y", 1.0}, {"yaw", 0.8}, {"corner", true},
      {"faces", J::array({{{"patch_id", 0}, {"coverage", faceCoverage({0.5}, 2.065)}},
          {{"patch_id", 1}, {"coverage", faceCoverage({1.7, 1.9}, 1.565, true)}}})}}});
  J accounts = J::array({
    {{"patch_id", 0}, {"planned", true}, {"covered_percent", 100.0}, {"stands", 2}},
    {{"patch_id", 1}, {"planned", true}, {"covered_percent", 90.0}, {"stands", 1}}});
  return {{"format", "room_plan/1"}, {"frame_id", "odom"}, {"success", true}, {"faces", faces}, {"stands", stands}, {"accounts", accounts}};
}

CoverageIntentOptions options()
{
  CoverageIntentOptions o;
  o.z_step_m = 0.1;
  o.z_min_m = 0.9;
  o.z_max_m = 1.5;
  return o;
}
}  // namespace

TEST(RoomPlan, ParsesStandsFacesAccountsAndKeepsTheOrder)
{
  const auto plan = parseRoomPlan(roomPlanJson().dump());
  ASSERT_EQ(plan.stands.size(), 2U);
  EXPECT_TRUE(plan.stands[1].corner);
  EXPECT_NEAR(plan.stands[1].yaw, 0.8, 1e-12);
  ASSERT_EQ(plan.stands[1].faces.size(), 2U);
  EXPECT_EQ(plan.stands[1].faces[1].patch_id, 1U);
  EXPECT_EQ(plan.stands[1].faces[1].plan.segments.size(), 2U);
  EXPECT_NEAR(plan.faces[0].area_m2, 6.0, 1e-12);
  EXPECT_NEAR(plan.faces[1].planned_percent, 90.0, 1e-12);
}

TEST(RoomPlan, RejectsForeignOrBrokenPlans)
{
  auto j = roomPlanJson();
  j["format"] = "something/1";
  EXPECT_THROW(parseRoomPlan(j.dump()), std::runtime_error);
  j = roomPlanJson();
  j["stands"][0]["faces"][0]["patch_id"] = 9;   // a face the plan does not list
  EXPECT_THROW(parseRoomPlan(j.dump()), std::runtime_error);
  j = roomPlanJson();
  j["stands"] = J::array();
  EXPECT_THROW(parseRoomPlan(j.dump()), std::runtime_error);
  j = roomPlanJson();
  j["faces"][0].erase("normal");
  EXPECT_THROW(parseRoomPlan(j.dump()), std::runtime_error);
  EXPECT_THROW(parseRoomPlan("not json"), std::runtime_error);
  EXPECT_THROW(loadRoomPlan("/nonexistent/room_plan.json"), std::runtime_error);
}

TEST(RoomPlan, ColumnsCarryTheirStandFaceAndWallDirection)
{
  const auto plan = parseRoomPlan(roomPlanJson().dump());
  const auto cols = buildRoomColumns(plan, options());
  // stand 0: 3 columns on east; stand 1: 1 on east, 2 on north
  ASSERT_EQ(cols.intents.size(), 6U);
  const std::vector<size_t> stand_expected = {0, 0, 0, 1, 1, 1};
  const std::vector<size_t> face_expected = {0, 0, 0, 0, 1, 1};
  EXPECT_EQ(cols.stand_of, stand_expected);
  EXPECT_EQ(cols.face_of, face_expected);
  for (size_t c = 0; c < cols.intents.size(); ++c) {
    const bool east = cols.face_of[c] == 0;
    EXPECT_NEAR(cols.wall_dir[c].d[0], east ? 1.0 : 0.0, 1e-12);   // minus the normal: toward the wall
    EXPECT_NEAR(cols.wall_dir[c].d[1], east ? 0.0 : 1.0, 1e-12);
    EXPECT_FALSE(cols.intents[c].poses.empty());
  }
  EXPECT_EQ(cols.intents[0].label, "room_east_column_0");
  EXPECT_EQ(cols.intents[5].label, "room_north_column_5");
  // the north columns are told apart by x (the tangent of a wall at +y), the east ones by y
  EXPECT_NEAR(cols.intents[4].poses.front().x, 1.7, 1e-9);
  EXPECT_NEAR(cols.intents[5].poses.front().x, 1.9, 1e-9);
  EXPECT_NEAR(cols.intents[1].poses.front().y, 0.0, 1e-9);
}

namespace
{
// A stand that works on the ceiling (id 2): two strokes along x at y = -0.3 and 0.3, ends 1 m apart, at z = 2.665.
J ceilingPlanJson(const std::string & kind, double nz)
{
  auto j = roomPlanJson();
  j["faces"].push_back({{"patch_id", 4}, {"name", "ceiling"}, {"kind", kind}, {"normal", {0.0, 0.0, nz}},
      {"u_range_m", {-2.0, 2.0}}, {"v_range_m", {-1.5, 1.5}}});
  J poses = J::array(), segs = J::array();
  size_t i = 0;
  for (const double y : {-0.3, 0.3}) {
    for (const double x : {-0.5, 0.5}) {
      poses.push_back({{"position", {{"x", x}, {"y", y}, {"z", 2.665}}}, {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}, {"w", 1.0}}}});
    }
    segs.push_back({{"start_index", i}, {"end_index", i + 1}});
    i += 2;
  }
  j["stands"].push_back({{"id", 2}, {"x", 0.0}, {"y", 0.0}, {"yaw", 0.0}, {"corner", false},
      {"faces", J::array({{{"patch_id", 4}, {"coverage", {{"path", {{"poses", poses}}}, {"segments", segs}}}}})}});
  return j;
}
}  // namespace

TEST(RoomPlan, ACeilingFaceGivesHorizontalStrokesWithTheWallDirectionUp)
{
  const auto plan = parseRoomPlan(ceilingPlanJson("ceiling", -1.0).dump());
  const auto cols = buildRoomColumns(plan, options());
  ASSERT_EQ(cols.intents.size(), 8U);   // 6 wall columns + 2 ceiling strokes
  for (size_t c = 6; c < 8; ++c) {
    EXPECT_EQ(cols.stand_of[c], 2U);
    EXPECT_NEAR(cols.wall_dir[c].d[2], 1.0, 1e-12);   // toward the ceiling
    const auto & poses = cols.intents[c].poses;
    ASSERT_GE(poses.size(), 10U);                      // 1 m at 0.1 m steps
    EXPECT_NEAR(poses.front().x, -0.5, 1e-9);
    EXPECT_NEAR(poses.back().x, 0.5, 1e-9);
    for (const auto & p : poses) {
      EXPECT_NEAR(p.z, 2.665, 1e-12);
      EXPECT_NEAR(p.y, poses.front().y, 1e-12);
    }
  }
  EXPECT_EQ(cols.intents[6].label, "room_ceiling_column_6");
  EXPECT_NEAR(cols.intents[6].poses.front().y, -0.3, 1e-12);
  EXPECT_NEAR(cols.intents[7].poses.front().y, 0.3, 1e-12);
  // the wall columns before it are unchanged
  EXPECT_NEAR(cols.wall_dir[0].d[0], 1.0, 1e-12);
}

TEST(RoomPlan, AFloorOrATiltedFaceIsRefused)
{
  EXPECT_THROW(buildRoomColumns(parseRoomPlan(ceilingPlanJson("floor", 1.0).dump()), options()), std::runtime_error);
  EXPECT_THROW(buildRoomColumns(parseRoomPlan(ceilingPlanJson("wall", -0.5).dump()), options()), std::runtime_error);
}

TEST(RoomPlan, StandPlaceholdersAreReplacedAndOtherTextIsKept)
{
  EXPECT_EQ(substituteStandPlaceholders("load scene_stand_{stand_id}.pcd wall {wall_id} {stand_id}", 3, 2),
    "load scene_stand_3.pcd wall 2 3");
  EXPECT_EQ(substituteStandPlaceholders("plain command ${HOME} {other}", 3, 2), "plain command ${HOME} {other}");
}

TEST(RoomPlan, CoveragePerFaceAndInTotalFromTheColumnOutcomes)
{
  const auto plan = parseRoomPlan(roomPlanJson().dump());
  const auto cols = buildRoomColumns(plan, options());
  // east: columns 0 1 2 (stand 0) and 3 (stand 1); north: 4 5. East all done but column 3 failed, north: 4 done, 5 partial.
  const auto s = summarizeRoomCoverage(plan, cols, {0, 1, 2, 4}, {5}, {3});
  ASSERT_EQ(s.faces.size(), 2U);
  EXPECT_EQ(s.faces[0].columns_total, 4U);
  EXPECT_EQ(s.faces[0].columns_done, 3U);
  EXPECT_EQ(s.faces[0].columns_failed, 1U);
  EXPECT_NEAR(s.faces[0].executed_share, 0.75, 1e-9);   // equal stroke lengths
  EXPECT_NEAR(s.faces[0].coverage_percent, 75.0, 1e-9);
  EXPECT_EQ(s.faces[1].columns_partial, 1U);
  EXPECT_NEAR(s.faces[1].coverage_percent, 0.5 * 90.0, 1e-9);
  // area weights: east 6 m2, north 8 m2
  EXPECT_NEAR(s.total_percent, (75.0 * 6.0 + 45.0 * 8.0) / 14.0, 1e-9);
  EXPECT_NEAR(s.min_face_percent, 45.0, 1e-9);
  const auto j = roomCoverageToJson(s, plan);
  EXPECT_EQ(j.at("faces").size(), 2U);
  EXPECT_EQ(j.at("faces")[1].at("name"), "north");
  EXPECT_NEAR(j.at("coverage_total_percent").get<double>(), s.total_percent, 1e-12);
  // the plan has no cut band here: the whole-face figures equal the band figures
  EXPECT_NEAR(s.total_of_full_faces_percent, s.total_percent, 1e-9);
  EXPECT_NEAR(s.faces[0].coverage_of_full_face_percent, s.faces[0].coverage_percent, 1e-9);
  // nothing run: zero everywhere, and a face without columns stays at zero
  const auto none = summarizeRoomCoverage(plan, cols, {}, {}, {});
  EXPECT_EQ(none.total_percent, 0.0);
  EXPECT_EQ(none.faces[0].columns_done, 0U);
}

TEST(RoomPlan, VerifyResultCarriesTheRoomBlockOnlyInRoomMode)
{
  const auto plan = parseRoomPlan(roomPlanJson().dump());
  const auto cols = buildRoomColumns(plan, options());
  MissionVerifyInput in;
  in.loaded = true;
  in.tracker_success = true;
  in.done = {0, 1, 2, 3, 4, 5};
  const auto result = buildMissionVerify(in);
  EXPECT_FALSE(missionVerifyToJson(result, in).contains("room"));
  in.room = roomCoverageToJson(summarizeRoomCoverage(plan, cols, in.done, {}, {}), plan);
  const auto j = missionVerifyToJson(result, in);
  ASSERT_TRUE(j.contains("room"));
  EXPECT_EQ(j["room"]["faces"].size(), 2U);
  EXPECT_NEAR(j["room"]["faces"][0]["coverage_percent"].get<double>(), 100.0, 1e-9);
  EXPECT_NEAR(j["room"]["faces"][1]["coverage_percent"].get<double>(), 90.0, 1e-9);
  EXPECT_NEAR(j["coverage_percent"].get<double>(), 100.0, 1e-9);   // the columns figure is unchanged
}

TEST(RoomPlan, ACutBandShowsAsLessThanTheWholeFace)
{
  auto j = roomPlanJson();
  j["faces"][0]["full_area_m2"] = 12.0;   // the east face is 6 m2 in the plan, 12 m2 whole
  const auto plan = parseRoomPlan(j.dump());
  const auto cols = buildRoomColumns(plan, options());
  const auto s = summarizeRoomCoverage(plan, cols, {0, 1, 2, 3, 4, 5}, {}, {});
  EXPECT_NEAR(s.faces[0].coverage_percent, 100.0, 1e-9);
  EXPECT_NEAR(s.faces[0].coverage_of_full_face_percent, 50.0, 1e-9);
  EXPECT_NEAR(s.faces[1].coverage_of_full_face_percent, 90.0, 1e-9);   // an uncut face keeps its figure
  EXPECT_NEAR(s.total_of_full_faces_percent, (100.0 * 6.0 + 90.0 * 8.0) / (12.0 + 8.0), 1e-9);
  EXPECT_GT(s.total_percent, s.total_of_full_faces_percent);
}

TEST(RoomPlan, SplitStrokeCutsAtTheLimitAndNeighboursShareTheirBoundaryPose)
{
  std::vector<core_types::Pose> line;
  for (int i = 0; i <= 32; ++i) {   // 1.6 m at 0.05 m
    core_types::Pose p;
    p.z = 0.6 + 0.05 * i;
    line.push_back(p);
  }
  const auto pieces = splitStroke(line, 0.4);
  ASSERT_EQ(pieces.size(), 4U);
  for (size_t k = 0; k < pieces.size(); ++k) {
    ASSERT_GE(pieces[k].size(), 2U);
    EXPECT_LE(pieces[k].back().z - pieces[k].front().z, 0.4 + 1e-9);
    if (k > 0) {
      EXPECT_DOUBLE_EQ(pieces[k].front().z, pieces[k - 1].back().z);   // nothing between two pieces is left out
    }
  }
  EXPECT_DOUBLE_EQ(pieces.front().front().z, 0.6);
  EXPECT_DOUBLE_EQ(pieces.back().back().z, line.back().z);
  EXPECT_EQ(splitStroke(line, 0.0).size(), 1U);     // 0 = off
  EXPECT_EQ(splitStroke(line, 5.0).size(), 1U);     // already short enough
  EXPECT_TRUE(splitStroke({}, 0.4).empty());
  // a descending stroke keeps its direction in every piece
  std::vector<core_types::Pose> down(line.rbegin(), line.rend());
  for (const auto & p : splitStroke(down, 0.4)) {
    EXPECT_GT(p.front().z, p.back().z);
  }
}

TEST(RoomPlan, MaxStrokeMakesMoreColumnsThatStillCoverTheSameStretch)
{
  const auto plan = parseRoomPlan(roomPlanJson().dump());
  const auto whole = buildRoomColumns(plan, options());
  const auto cut = buildRoomColumns(plan, options(), 0.12);   // the columns are 0.3 m tall (z 1.0 to 1.3)
  EXPECT_GT(cut.intents.size(), whole.intents.size());
  std::set<std::string> labels;
  for (size_t c = 0; c < cut.intents.size(); ++c) {
    EXPECT_TRUE(labels.insert(cut.intents[c].label).second) << cut.intents[c].label;
    const auto & p = cut.intents[c].poses;
    ASSERT_GE(p.size(), 2U);
    EXPECT_LE(std::abs(p.back().z - p.front().z), 0.12 + 1e-9);
  }
  // per stand and face the pieces span the same z range as the whole columns
  auto range = [](const RoomColumns & r, size_t stand, size_t face) {
      double lo = 1e9, hi = -1e9;
      for (size_t c = 0; c < r.intents.size(); ++c) {
        if (r.stand_of[c] != stand || r.face_of[c] != face) {continue;}
        for (const auto & p : r.intents[c].poses) {lo = std::min(lo, p.z); hi = std::max(hi, p.z);}
      }
      return std::make_pair(lo, hi);
    };
  EXPECT_EQ(range(cut, 0, 0), range(whole, 0, 0));
  EXPECT_EQ(range(cut, 1, 1), range(whole, 1, 1));
  // the summary counts pieces: all pieces done = the face done
  std::vector<size_t> all(cut.intents.size());
  for (size_t i = 0; i < all.size(); ++i) {all[i] = i;}
  const auto s = summarizeRoomCoverage(plan, cut, all, {}, {});
  EXPECT_NEAR(s.faces[0].executed_share, 1.0, 1e-9);
}
