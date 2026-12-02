#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <string>

#include <nlohmann/json.hpp>

#include "coverage_planner/core/wall_basis.hpp"
#include "coverage_planner/core/wall_openings.hpp"
#include "coverage_planner/core/wall_rasterizer.hpp"
#include "coverage_planner/core/wall_scene_loader.hpp"

using namespace coverage_planner;

namespace
{

#ifndef WALL_SCENE_SAMPLE_PATH
#error "WALL_SCENE_SAMPLE_PATH must be provided by CMake (-D)"
#endif

WallOpening makeOpening(double u0, double u1, double v0, double v1, uint32_t wall = 0)
{
  WallOpening o;
  o.id = 7;
  o.parent_wall = wall;
  o.u_min = u0;
  o.u_max = u1;
  o.v_min = v0;
  o.v_max = v1;
  return o;
}

WallPlane makeWall()
{
  WallPlane wall;
  wall.id = 0;
  wall.pose.header.frame_id = "map";
  wall.pose.pose = encodeWallBasis(
    Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(0, 0, 1),
    Eigen::Vector3d(0, -1, 0));
  wall.u_max = 2.0;
  wall.v_max = 1.0;
  return wall;
}

}  // namespace

TEST(WallOpenings, InflateGrowsAndOrdersBounds)
{
  const auto o = inflateOpening(makeOpening(1.2, 0.8, 0.6, 0.4), 0.05);
  EXPECT_DOUBLE_EQ(o.u_min, 0.75);
  EXPECT_DOUBLE_EQ(o.u_max, 1.25);
  EXPECT_DOUBLE_EQ(o.v_min, 0.35);
  EXPECT_DOUBLE_EQ(o.v_max, 0.65);
  const auto n = inflateOpening(makeOpening(0.8, 1.2, 0.4, 0.6), -1.0);
  EXPECT_DOUBLE_EQ(n.u_min, 0.8);
}

TEST(WallOpenings, ToObstaclesClampsFiltersAndIsFlush)
{
  const auto wall = makeWall();
  const auto obs = openingsToObstacles(
    wall,
    {makeOpening(1.9, 2.5, 0.2, 0.4),          // sticks out of the wall: clamped
      makeOpening(0.5, 0.6, 0.5, 0.6, 3),      // other wall: dropped
      makeOpening(5.0, 6.0, 0.2, 0.4),         // outside: dropped
      makeOpening(0.5, 0.5, 0.2, 0.4)},        // empty without margin: dropped
    0.0);
  ASSERT_EQ(obs.size(), 1u);
  EXPECT_DOUBLE_EQ(obs[0].u_min, 1.9);
  EXPECT_DOUBLE_EQ(obs[0].u_max, 2.0);
  EXPECT_DOUBLE_EQ(obs[0].height_m, 0.0);
  EXPECT_EQ(obs[0].id, 7u);
  // The same zero-width opening survives once a margin gives it area.
  EXPECT_EQ(openingsToObstacles(wall, {makeOpening(0.5, 0.5, 0.2, 0.4)}, 0.05).size(), 1u);
}

TEST(WallOpenings, VerticalStrokeSplitAroundOpeningWithMargin)
{
  // Opening v in [0.4, 0.6] at u in [0.9, 1.1]; stroke at u = 1.0 from v 0 to 1.
  const auto segs = splitStrokeAroundOpenings(
    {1.0, 0.0}, {1.0, 1.0}, {makeOpening(0.9, 1.1, 0.4, 0.6)}, 0.05);
  ASSERT_EQ(segs.size(), 2u);
  EXPECT_NEAR(segs[0].a.v, 0.0, 1e-12);
  EXPECT_NEAR(segs[0].b.v, 0.35, 1e-12);
  EXPECT_NEAR(segs[1].a.v, 0.65, 1e-12);
  EXPECT_NEAR(segs[1].b.v, 1.0, 1e-12);
}

TEST(WallOpenings, StrokeOutsideOrAlongTheMarginIsUntouched)
{
  const auto op = makeOpening(0.9, 1.1, 0.4, 0.6);
  // Clear of the margin box (u 0.85..1.15).
  EXPECT_EQ(splitStrokeAroundOpenings({1.3, 0.0}, {1.3, 1.0}, {op}, 0.05).size(), 1u);
  // Runs exactly along the margin edge: a graze, kept whole.
  const auto graze = splitStrokeAroundOpenings({0.85, 0.0}, {0.85, 1.0}, {op}, 0.05);
  ASSERT_EQ(graze.size(), 1u);
  EXPECT_NEAR(graze[0].b.v, 1.0, 1e-12);
  // The margin matters: u = 0.88 is outside the bare opening but inside the margin box.
  EXPECT_EQ(splitStrokeAroundOpenings({0.88, 0.0}, {0.88, 1.0}, {op}, 0.0).size(), 1u);
  EXPECT_EQ(splitStrokeAroundOpenings({0.88, 0.0}, {0.88, 1.0}, {op}, 0.05).size(), 2u);
}

TEST(WallOpenings, StrokeFullyInsideIsDroppedAndOverlapsMerge)
{
  EXPECT_TRUE(
    splitStrokeAroundOpenings({1.0, 0.45}, {1.0, 0.55}, {makeOpening(0.9, 1.1, 0.4, 0.6)}, 0.0)
    .empty());
  // Two overlapping openings leave one gap-free cut: pieces 0..0.3 and 0.8..1.
  const auto segs = splitStrokeAroundOpenings(
    {1.0, 0.0}, {1.0, 1.0},
    {makeOpening(0.9, 1.1, 0.3, 0.6), makeOpening(0.9, 1.1, 0.5, 0.8)}, 0.0);
  ASSERT_EQ(segs.size(), 2u);
  EXPECT_NEAR(segs[0].b.v, 0.3, 1e-12);
  EXPECT_NEAR(segs[1].a.v, 0.8, 1e-12);
}

TEST(WallOpenings, MinLengthDropsSlivers)
{
  const auto op = makeOpening(0.9, 1.1, 0.02, 0.6);
  EXPECT_EQ(splitStrokeAroundOpenings({1.0, 0.0}, {1.0, 1.0}, {op}, 0.0, 0.0).size(), 2u);
  EXPECT_EQ(splitStrokeAroundOpenings({1.0, 0.0}, {1.0, 1.0}, {op}, 0.0, 0.05).size(), 1u);
}

TEST(WallOpenings, DiagonalStrokeAndDegenerateStroke)
{
  const auto segs = splitStrokeAroundOpenings(
    {0.0, 0.0}, {2.0, 1.0}, {makeOpening(0.9, 1.1, 0.0, 1.0)}, 0.0);
  ASSERT_EQ(segs.size(), 2u);
  EXPECT_NEAR(segs[0].b.u, 0.9, 1e-12);
  EXPECT_NEAR(segs[1].a.u, 1.1, 1e-12);
  EXPECT_TRUE(splitStrokeAroundOpenings({1.0, 0.5}, {1.0, 0.5}, {}, 0.0).empty());
}

TEST(WallOpenings, RasterizedGridBlocksTheOpeningPlusMargin)
{
  const auto wall = makeWall();
  ToolCoverage tool;
  tool.obstacle_inflation_radius_m = 0.0;
  const double res = 0.05;
  const auto obs = openingsToObstacles(wall, {makeOpening(0.9, 1.1, 0.4, 0.6)}, 0.1);
  const auto grid = rasterizeWallCoverageGrid(wall, obs, tool, res, "map");
  auto at = [&](double u, double v) {
      return grid.data[static_cast<size_t>(v / res) * grid.info.width + static_cast<size_t>(u / res)];
    };
  EXPECT_GT(at(1.0, 0.5), 0);    // the opening
  EXPECT_GT(at(0.82, 0.5), 0);   // inside the margin
  EXPECT_EQ(at(0.5, 0.5), 0);    // clear wall
  EXPECT_EQ(at(1.0, 0.8), 0);    // above the margin box
}

TEST(WallOpenings, LoaderReadsOpeningsForTheRightWallOnly)
{
  std::ifstream in(WALL_SCENE_SAMPLE_PATH);
  auto scene = nlohmann::json::parse(in);
  auto make = [](int id, int wall, double u0) {
      return nlohmann::json{{"id", id}, {"parent_wall", wall},
        {"uv_on_wall", {{"u", {u0, u0 + 0.5}}, {"v", {0.1, 0.9}}}}};
    };
  scene["openings"] = nlohmann::json::array({make(1, 0, 0.2), make(2, 1, 0.3)});
  const std::string path = std::string(::testing::TempDir()) + "wall_openings_scene.json";
  {
    std::ofstream out(path);
    out << scene.dump();
  }
  const auto q = loadWallScene(path, 0);
  std::remove(path.c_str());
  ASSERT_EQ(q.openings.size(), 1u);
  EXPECT_EQ(q.openings[0].id, 1u);
  EXPECT_DOUBLE_EQ(q.openings[0].u_max, 0.7);
  // No key in the stock sample: none.
  EXPECT_TRUE(loadWallScene(WALL_SCENE_SAMPLE_PATH, 0).openings.empty());
}
