#include <gtest/gtest.h>

#include <cmath>
#include <nlohmann/json.hpp>
#include <sstream>

#include "collision_audit/joint_log.hpp"
#include "collision_audit/report.hpp"
#include "collision_audit/sampling.hpp"
#include "collision_audit/scene_spec.hpp"
#include "collision_audit/segments.hpp"

using namespace collision_audit;

TEST(JointLog, ParsesJointsBaseAndSkipsBadRows)
{
  std::istringstream in(
    "t,lift_joint,arm_joint_1,base_x,base_y,base_yaw\n"
    "0.0,0.1,0.2,nan,nan,nan\n"
    "0.1,0.1,0.3,1.0,2.0,0.5\n"
    "0.2,nan,0.3,1.0,2.0,0.5\n"       // nan joint: skipped
    "0.05,0.1,0.3,1.0,2.0,0.5\n"      // time going back: skipped
    "0.3,0.1,0.4,nan,nan,nan\n"       // nan base keeps the last good pose
    "junk\n");
  auto log = parseJointLogCsv(in);
  ASSERT_EQ(log.names.size(), 2u);
  EXPECT_EQ(log.names[1], "arm_joint_1");
  ASSERT_EQ(log.samples.size(), 3u);
  EXPECT_EQ(log.skipped_rows, 3);
  EXPECT_TRUE(log.has_base);
  EXPECT_DOUBLE_EQ(log.samples[0].base_x, 0.0);   // before the first good pose
  EXPECT_DOUBLE_EQ(log.samples[2].base_y, 2.0);
  EXPECT_DOUBLE_EQ(log.samples[2].q[1], 0.4);
}

TEST(JointLog, NoBaseColumnsAndBadHeader)
{
  std::istringstream in("t,a,b\n0,1,2\n1,1,3\n");
  auto log = parseJointLogCsv(in);
  EXPECT_FALSE(log.has_base);
  std::istringstream bad("x,a\n1,2\n");
  EXPECT_THROW(parseJointLogCsv(bad), std::runtime_error);
  std::istringstream dup("t,a,a\n1,2,3\n");
  EXPECT_THROW(parseJointLogCsv(dup), std::runtime_error);
}

TEST(JointLog, StartJson)
{
  EXPECT_DOUBLE_EQ(*parseStartJson("{\"wall_start\": 1700000000.5}"), 1700000000.5);
  EXPECT_FALSE(parseStartJson("{}").has_value());
  EXPECT_FALSE(parseStartJson("nope").has_value());
}

static SegmentTable table()
{
  return parseSegmentsJson(R"J({
    "margin_s": 1.0,
    "segments": [
      {"label": "room_east_column_1_approach", "stage": "approach", "face": "room_east", "t_start": 100, "t_end": 110},
      {"label": "room_east_column_1_contact", "stage": "contact", "face": "room_east", "t_start": 110, "t_end": 130},
      {"label": "wall_column_2_press", "stage": "press", "face": null, "t_start": 120, "t_end": 125}],
    "windows": [{"start": 110, "end": 130, "target": "^room_east(?![A-Za-z0-9])"}]})J");
}

TEST(Segments, SegmentAtPicksNarrowestAndGap)
{
  auto t = table();
  EXPECT_EQ(t.segmentAt(105), "room_east_column_1_approach");
  EXPECT_EQ(t.segmentAt(122), "wall_column_2_press");
  EXPECT_EQ(t.segmentAt(200), "between_segments");
}

TEST(Segments, ToolContactAllowedOnlyOnTargetInWindow)
{
  auto t = table();
  EXPECT_TRUE(t.allowsToolContact(115, "room_east"));
  EXPECT_TRUE(t.allowsToolContact(130.9, "room_east"));      // margin
  EXPECT_FALSE(t.allowsToolContact(132, "room_east"));
  EXPECT_FALSE(t.allowsToolContact(115, "room_north"));
  EXPECT_FALSE(t.allowsToolContact(115, "room_eastern"));    // regex lookahead like collision_score
}

TEST(Sampling, StepsFollowTcpAndJointLimits)
{
  SamplingLimits lim;
  EXPECT_EQ(substeps({0, 0}, {0.005, 0}, 0.002, 0, 0, lim), 1);
  EXPECT_EQ(substeps({0, 0}, {0.05, 0.02}, 0.0, 0, 0, lim), 5);          // 0.05 rad / 0.01
  EXPECT_EQ(substeps({0}, {0.001}, 0.034, 0, 0, lim), 4);                 // 3.4 cm of TCP travel
  EXPECT_EQ(substeps({0}, {0}, 0, 0.25, 0, lim), 25);                     // base translation
  EXPECT_EQ(substeps({0}, {0}, 0, 0, -0.095, lim), 10);                   // base yaw
  bool capped = false;
  EXPECT_EQ(substeps({0}, {1e6}, 0, 0, 0, lim, &capped), lim.max_substeps);
  EXPECT_TRUE(capped);
  EXPECT_NEAR(wrapAngle(3.5), 3.5 - 2 * M_PI, 1e-12);
}

TEST(Scene, WallSceneToBoxesBehindTheFace)
{
  auto boxes = boxesFromWallScene(R"({"walls": [
    {"id": 0, "name": "east", "origin_xyz": [2, 0, 2.6], "basis_u": [0, 1, 0], "basis_v": [0, 0, -1],
     "normal_outward": [-1, 0, 0], "u_range_m": [-1.5, 1.5], "v_range_m": [0, 2.6]},
    {"id": 3, "origin_xyz": [0, 0, 2], "basis_u": [1, 0, 0], "basis_v": [0, 0, -1],
     "normal_outward": [0, 1, 0], "u_range_m": [0, 2], "v_range_m": [0, 2]}]})", 0.1);
  ASSERT_EQ(boxes.size(), 2u);
  EXPECT_EQ(boxes[0].group, "room_east");
  EXPECT_EQ(boxes[1].group, "wall_3");
  EXPECT_NEAR(boxes[0].center.x(), 2.05, 1e-12);    // the solid is on the far side of x = 2
  EXPECT_NEAR(boxes[0].center.z(), 2.6 - 1.3, 1e-12);
  EXPECT_NEAR(boxes[0].size.x(), 3.0, 1e-12);
  EXPECT_NEAR(boxes[0].size.y(), 2.6, 1e-12);
  EXPECT_NEAR(boxes[0].size.z(), 0.1, 1e-12);
  EXPECT_NEAR(boxes[0].rotation.determinant(), 1.0, 1e-9);
  EXPECT_THROW(boxesFromWallScene("{\"walls\": []}"), std::runtime_error);
}

TEST(Scene, AsciiPcdVoxels)
{
  std::istringstream in("# .PCD v0.7\nFIELDS x y z\nDATA ascii\n0.001 0.001 0.001\n0.002 0.003 0.004\n0.031 0.001 0.001\nnan nan nan\n");
  auto boxes = boxesFromAsciiPcd(in, 0.02);
  ASSERT_EQ(boxes.size(), 2u);
  EXPECT_EQ(boxes[0].group, "scene_cloud");
  std::istringstream bin("DATA binary\n");
  EXPECT_THROW(boxesFromAsciiPcd(bin, 0.02), std::runtime_error);
}

static ContactObs link_obj(const std::string & l, const std::string & o, double d = 0.01)
{
  return {l, o, false, true, d};
}

TEST(Auditor, OneEventPerOnsetWithSegmentAndDepth)
{
  AuditConfig cfg;
  auto tab = table();
  // wall = wall_start + t ; choose wall_start = 100 so t = 5 -> wall 105
  Auditor a(cfg, tab, true, 100.0);
  a.feed(0.0, {}, true);
  a.feed(5.0, {link_obj("arm_forearm_link", "room_east", 0.01)}, true);          // wall 105: approach, collision
  a.feed(5.5, {link_obj("arm_forearm_link", "room_east", 0.03)}, false);         // continues, deeper
  a.feed(6.0, {}, true);
  a.feed(7.0, {link_obj("arm_forearm_link", "room_east", 0.02)}, true);          // new onset
  
  auto s = a.finish();
  ASSERT_EQ(s.events.size(), 2u);
  EXPECT_EQ(s.events[0].type, "link_world");
  EXPECT_NEAR(s.events[0].depth, 0.03, 1e-12);
  EXPECT_NEAR(s.events[0].duration_s, 0.5, 1e-12);
  EXPECT_EQ(s.events[0].segment, "room_east_column_1_approach");
  EXPECT_EQ(s.events[0].pair, "arm_forearm_link <-> room_east");
  EXPECT_EQ(s.checked_states, 4);
  EXPECT_EQ(s.interpolated_states, 1);
}

TEST(Auditor, ToolPadOnTargetInContactStageIsAllowedElsewhereNot)
{
  AuditConfig cfg;
  auto tab = table();   // contact window 110..130 wall
  Auditor a(cfg, tab, true, 100.0);
  a.feed(15.0, {link_obj("tool_mount_link", "room_east")}, true);     // wall 115, contact stage: allowed
  a.feed(16.0, {link_obj("tool_mount_link", "room_north")}, true);    // wrong wall inside a window
  a.feed(60.0, {link_obj("tool_mount_link", "room_east")}, true);     // wall 160: outside every stage
  a.feed(61.0, {{"arm_wrist_1_link", "tool_mount_link", false, false, 0.002}}, true);   // self
  auto s = a.finish();
  ASSERT_EQ(s.events.size(), 3u);
  EXPECT_EQ(s.allowed_state_contacts, 1);
  EXPECT_EQ(s.events[0].type, "tool_non_target");
  EXPECT_EQ(s.events[1].type, "tool_target_outside_stage");
  EXPECT_EQ(s.events[1].segment, "between_segments");
  EXPECT_EQ(s.events[2].type, "self");
}

TEST(Auditor, WithoutWallClockNothingIsAllowed)
{
  Auditor a(AuditConfig{}, table(), false, 0.0);
  a.feed(15.0, {link_obj("tool_mount_link", "room_east")}, true);
  auto s = a.finish();
  ASSERT_EQ(s.events.size(), 1u);
  EXPECT_EQ(s.events[0].segment, "unknown");
}

TEST(Report, SchemaFieldsAndCounts)
{
  AuditConfig cfg;
  Auditor a(cfg, table(), true, 100.0);
  a.feed(0.0, {}, true);
  a.feed(5.0, {link_obj("base_link", "room_east", 0.004)}, true);
  ReportMeta m;
  m.padding_m = 0.01;
  m.unverified_reasons = {"base pose assumed"};
  auto j = nlohmann::json::parse(buildReportJson(a.finish(), cfg, m));
  EXPECT_EQ(j["schema"], "collision_audit/1");
  EXPECT_EQ(j["count"], 1);
  EXPECT_EQ(j["checked_states"], 2);
  EXPECT_EQ(j["model"], "planning_scene_acm");
  EXPECT_FALSE(j["passed"].get<bool>());
  EXPECT_FALSE(j["verified"].get<bool>());
  ASSERT_EQ(j["events"].size(), 1u);
  EXPECT_TRUE(j["events"][0].contains("t") && j["events"][0].contains("pair") && j["events"][0].contains("depth") &&
    j["events"][0].contains("segment"));
  EXPECT_EQ(j["by_pair"]["base_link <-> room_east"], 1);
  Auditor b(cfg, table(), true, 100.0);
  b.feed(0.0, {}, true);
  auto k = nlohmann::json::parse(buildReportJson(b.finish(), cfg, ReportMeta{}));
  EXPECT_TRUE(k["passed"].get<bool>());
  EXPECT_EQ(k["count"], 0);
}
