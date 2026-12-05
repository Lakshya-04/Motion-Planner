#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <set>

#include "coverage_planner/core/faceted_surface.hpp"
#include "coverage_planner/core/room_coverage.hpp"

using namespace coverage_planner;  // NOLINT

namespace
{
constexpr double kRoomX = 4.0, kRoomY = 3.0, kCeilingZ = 2.6;

ToolCoverageProfile contactTool()
{
  ToolCoverageProfile t;
  t.name = "wipe";
  t.task.contact = true;
  t.task.standoff_m = 0.0;
  t.coverage.swath_m = 0.3;
  t.coverage.overlap_pct = 20.0;
  t.coverage.sweep_direction = "vertical";
  t.coverage.obstacle_inflation_radius_m = 0.0;
  t.coverage.passes = {PassVariant{}};
  return t;
}

// Four walls (inward normals, ids 0..3) and the ceiling (id 4) of a 4 x 3 m room, 2.6 m high.
std::vector<SurfacePatch> room(double rx = kRoomX, double ry = kRoomY, double height = kCeilingZ)
{
  const std::vector<Eigen::Vector2d> outline = {{0, 0}, {rx, 0}, {rx, ry}, {0, ry}, {0, 0}};
  auto patches = makeFacetedWall(outline, 0.0, height, WorkingSide::kLeft, 0);
  patches.push_back(makeCeilingPatch(0, rx, -ry, 0, height, 4));
  return patches;
}

// A stated arm: 1.1 m sphere around a shoulder the lift moves between 0.4 and 1.9 m.
RoomCoverageOptions options()
{
  RoomCoverageOptions o;
  o.reach.arm_reach_m = 1.1;
  o.reach.lift_min_m = 0.0;
  o.reach.lift_max_m = 1.5;
  o.reach.arm_mount_offset_z = 0.4;
  o.reach.footprint_radius_m = 0.35;
  o.reach.wall_clearance_m = 0.10;
  o.coverage.resolution = 0.05;
  return o;
}

double distToWalls(const Eigen::Vector2d & p)
{
  return std::min({p.x(), kRoomX - p.x(), p.y(), kRoomY - p.y()});
}
}  // namespace

TEST(RoomCoverage, AllFiveFacesArePlannedAndEveryCellIsCovered)
{
  const auto patches = room();
  ASSERT_EQ(patches.size(), 5U);
  const auto plan = planRoomCoverage(patches, contactTool(), options());
  ASSERT_TRUE(plan.success) << plan.message;
  ASSERT_EQ(plan.accounts.size(), 5U);
  for (const auto & a : plan.accounts) {
    EXPECT_TRUE(a.planned) << a.patch_id << " " << a.message;
    EXPECT_GE(a.covered_percent, 99.9) << "patch " << a.patch_id << " " << surfaceKindName(a.kind);
    EXPECT_GT(a.target_cells, 0U);
    EXPECT_GT(a.stands, 0U);
    EXPECT_EQ(a.unowned_cells, 0U) << a.patch_id;
    EXPECT_EQ(a.multiply_owned_cells, 0U) << a.patch_id;
  }
  EXPECT_EQ(plan.accounts[4].kind, SurfaceKind::kCeiling);
  EXPECT_GE(plan.min_covered_percent, 99.9);
}

TEST(RoomCoverage, EveryStandIsInsideTheRoomAndOutsideWallClearance)
{
  const auto patches = room();
  const auto o = options();
  const auto plan = planRoomCoverage(patches, contactTool(), o);
  ASSERT_TRUE(plan.success) << plan.message;
  const double keep = o.reach.footprint_radius_m + o.reach.wall_clearance_m;
  for (const auto & s : plan.stands) {
    EXPECT_GE(s.xy.x(), keep - 1e-6);
    EXPECT_LE(s.xy.x(), kRoomX - keep + 1e-6);
    EXPECT_GE(s.xy.y(), keep - 1e-6);
    EXPECT_LE(s.xy.y(), kRoomY - keep + 1e-6);
    EXPECT_GE(distToWalls(s.xy), keep - 1e-6);
    EXPECT_TRUE(standAllowedInRoom(patches, o, s.xy));
  }
  EXPECT_TRUE(checkRoomPlan(plan, patches, contactTool(), o).empty());
  // stands do not coincide
  for (size_t i = 0; i < plan.stands.size(); ++i) {
    for (size_t j = i + 1; j < plan.stands.size(); ++j) {
      EXPECT_GE((plan.stands[i].xy - plan.stands[j].xy).norm(), o.min_stand_separation_m);
    }
  }
}

TEST(RoomCoverage, CeilingStandsReachTheirTilesWithTheStatedArm)
{
  const auto patches = room();
  const auto o = options();
  const auto plan = planRoomCoverage(patches, contactTool(), o);
  ASSERT_TRUE(plan.success) << plan.message;
  const double h_lo = o.reach.lift_min_m + o.reach.arm_mount_offset_z;
  const double h_hi = o.reach.lift_max_m + o.reach.arm_mount_offset_z;
  size_t ceiling_columns = 0;
  for (const auto & s : plan.stands) {
    for (const auto & c : s.columns) {
      if (c.kind != SurfaceKind::kCeiling) {continue;}
      ++ceiling_columns;
      for (const double u : {c.u_min, c.u_max}) {
        for (const double v : {c.v_min, c.v_max}) {
          const Eigen::Vector3d w = patches[c.patch_index].point(u, v);
          EXPECT_NEAR(w.z(), kCeilingZ, 1e-9);
          const double dz = std::max({0.0, w.z() - h_hi, h_lo - w.z()});
          const double d = std::hypot((w.head<2>() - s.xy).norm(), dz);
          EXPECT_LE(d, o.reach.arm_reach_m) << "stand " << s.xy.transpose();
        }
      }
    }
  }
  EXPECT_GE(ceiling_columns, 2U);
  // A stated arm that is too short to reach the ceiling leaves it unplanned and says so.
  auto shortArm = o;
  shortArm.reach.arm_reach_m = 0.6;
  const auto bad = planRoomCoverage(patches, contactTool(), shortArm);
  EXPECT_FALSE(bad.success);
  EXPECT_FALSE(bad.accounts[4].planned);
  EXPECT_EQ(bad.accounts[4].covered_percent, 0.0);
  EXPECT_FALSE(bad.accounts[4].message.empty());
}

TEST(RoomCoverage, ColumnsOfEachWallAreDisjointAndFillTheWall)
{
  const auto patches = room();
  const auto plan = planRoomCoverage(patches, contactTool(), options());
  ASSERT_TRUE(plan.success) << plan.message;
  for (size_t i = 0; i < 4; ++i) {
    std::vector<std::pair<double, double>> iv;
    for (const auto & s : plan.stands) {
      for (const auto & c : s.columns) {
        if (c.patch_index == i) {iv.emplace_back(c.u_min, c.u_max);}
      }
    }
    std::sort(iv.begin(), iv.end());
    ASSERT_FALSE(iv.empty());
    EXPECT_NEAR(iv.front().first, patches[i].u_min, 1e-9);
    EXPECT_NEAR(iv.back().second, patches[i].u_max, 1e-9);
    for (size_t k = 1; k < iv.size(); ++k) {EXPECT_NEAR(iv[k].first, iv[k - 1].second, 1e-9) << "wall " << i;}
  }
}

TEST(RoomCoverage, CornerStandsServeBothWallsAndSaveStands)
{
  const auto patches = room();
  auto with = options();
  auto without = options();
  without.use_corner_stands = false;
  const auto a = planRoomCoverage(patches, contactTool(), with);
  const auto b = planRoomCoverage(patches, contactTool(), without);
  ASSERT_TRUE(a.success) << a.message;
  ASSERT_TRUE(b.success) << b.message;
  size_t corners = 0;
  for (const auto & s : a.stands) {
    if (!s.corner) {continue;}
    ++corners;
    ASSERT_EQ(s.columns.size(), 2U);
    EXPECT_NE(s.columns[0].patch_index, s.columns[1].patch_index);
  }
  EXPECT_GE(corners, 1U);
  auto wallStands = [](const RoomCoveragePlan & p) {
      size_t n = 0;
      for (const auto & s : p.stands) {
        n += std::any_of(s.columns.begin(), s.columns.end(),
            [](const StandColumns & c) {return c.kind == SurfaceKind::kWall;}) ? 1 : 0;
      }
      return n;
    };
  EXPECT_LT(wallStands(a), wallStands(b));
  // either way no gap and no double ownership and full coverage
  for (const auto * p : {&a, &b}) {
    for (const auto & acc : p->accounts) {
      EXPECT_EQ(acc.unowned_cells, 0U);
      EXPECT_EQ(acc.multiply_owned_cells, 0U);
      EXPECT_GE(acc.covered_percent, 99.9);
    }
  }
}

TEST(RoomCoverage, WallsAreVisitedBeforeTheCeilingAndTheOrderIsShort)
{
  const auto patches = room();
  auto o = options();
  o.use_start = true;
  o.start_xy = Eigen::Vector2d(0.6, 0.6);
  const auto plan = planRoomCoverage(patches, contactTool(), o);
  ASSERT_TRUE(plan.success) << plan.message;
  bool seen_ceiling = false;
  for (const auto & s : plan.stands) {
    const bool ceiling = s.columns[0].kind == SurfaceKind::kCeiling;
    if (seen_ceiling) {EXPECT_TRUE(ceiling);}
    seen_ceiling = seen_ceiling || ceiling;
  }
  EXPECT_TRUE(seen_ceiling);
  // the wall stands go round the room: no longer than the inner perimeter plus the legs to and from
  // the corner, so no stand is revisited across the room
  double wall_len = 0.0;
  size_t last_wall = 0;
  for (size_t i = 0; i < plan.stands.size(); ++i) {
    if (plan.stands[i].columns[0].kind == SurfaceKind::kWall) {last_wall = i;}
  }
  Eigen::Vector2d at = o.start_xy;
  for (size_t i = 0; i <= last_wall; ++i) {wall_len += (plan.stands[i].xy - at).norm(); at = plan.stands[i].xy;}
  const double inner_perimeter = 2.0 * ((kRoomX - 0.9) + (kRoomY - 0.9));
  EXPECT_LE(wall_len, inner_perimeter + 1.0);
  EXPECT_GT(plan.path_length_m, wall_len);
}

TEST(RoomCoverage, ObstacleKeepsStandsAwayAndStillCoversEverything)
{
  const auto patches = room();
  auto o = options();
  o.obstacles.push_back({1.8, 2.2, 1.2, 1.8});   // a pillar in the middle of the floor
  const auto plan = planRoomCoverage(patches, contactTool(), o);
  ASSERT_TRUE(plan.success) << plan.message;
  for (const auto & s : plan.stands) {
    const double dx = std::max({1.8 - s.xy.x(), 0.0, s.xy.x() - 2.2});
    const double dy = std::max({1.2 - s.xy.y(), 0.0, s.xy.y() - 1.8});
    EXPECT_GE(std::hypot(dx, dy), 0.45 - 1e-6);
  }
  EXPECT_GE(plan.min_covered_percent, 99.9);
}

TEST(RoomCoverage, InvalidInputIsReportedNotThrown)
{
  auto o = options();
  EXPECT_FALSE(planRoomCoverage({}, contactTool(), o).success);
  const auto patches = room();
  o.reach.arm_reach_m = 0.0;
  EXPECT_FALSE(planRoomCoverage(patches, contactTool(), o).message.empty());
  o = options();
  o.coverage.resolution = 0.0;
  EXPECT_FALSE(planRoomCoverage(patches, contactTool(), o).message.empty());
  // a wall taller than lift + arm can reach is reported, not planned
  o = options();
  o.reach.arm_reach_m = 0.5;
  const auto plan = planRoomCoverage(patches, contactTool(), o);
  EXPECT_FALSE(plan.success);
  EXPECT_FALSE(plan.accounts[0].planned);
}

TEST(RoomCoverage, Deterministic)
{
  const auto patches = room();
  const auto a = planRoomCoverage(patches, contactTool(), options());
  const auto b = planRoomCoverage(patches, contactTool(), options());
  ASSERT_EQ(a.stands.size(), b.stands.size());
  for (size_t i = 0; i < a.stands.size(); ++i) {EXPECT_EQ(a.stands[i].xy, b.stands[i].xy);}
}

TEST(RoomCoverage, SuccessNeedsTheRequiredCoverage)
{
  const auto patches = room();
  auto o = options();
  const auto ok = planRoomCoverage(patches, contactTool(), o);
  EXPECT_TRUE(ok.success) << ok.message;
  EXPECT_GE(ok.min_covered_percent, o.required_coverage_percent);
  // everything is planned, owned once and covered, but the bar is above what a plan can reach
  o.required_coverage_percent = 100.5;
  const auto strict = planRoomCoverage(patches, contactTool(), o);
  EXPECT_FALSE(strict.success);
  for (const auto & a : strict.accounts) {EXPECT_TRUE(a.planned);}
  EXPECT_GE(strict.min_covered_percent, 99.9);
}

TEST(RoomCoverage, PatchSizeThatIsNotAMultipleOfTheResolution)
{
  // remainders of 0.02 and 0.01 m on a 0.05 m raster: the last cell centre is past the patch edge
  const auto patches = room(4.02, 3.01, 2.62);
  const auto plan = planRoomCoverage(patches, contactTool(), options());
  ASSERT_TRUE(plan.success) << plan.message;
  for (const auto & a : plan.accounts) {
    EXPECT_EQ(a.unowned_cells, 0U) << a.patch_id;
    EXPECT_EQ(a.multiply_owned_cells, 0U) << a.patch_id;
    EXPECT_GE(a.covered_percent, 99.9) << a.patch_id;
  }
  EXPECT_TRUE(checkRoomPlan(plan, patches, contactTool(), options()).empty());
}

TEST(RoomCoverage, NoSliverColumnsAreLeftUnplanned)
{
  // sweep dimensions that leave a sub-cell remainder at a chunk end for several sizes
  for (const double rx : {3.97, 4.03, 4.46, 5.01}) {
    const auto patches = room(rx, 3.0, 2.6);
    const auto plan = planRoomCoverage(patches, contactTool(), options());
    ASSERT_TRUE(plan.success) << rx << " " << plan.message;
    for (size_t i = 0; i < 4; ++i) {
      double covered = 0.0;
      for (const auto & s : plan.stands) {
        for (const auto & c : s.columns) {
          if (c.patch_index == i) {covered += c.u_max - c.u_min;}
        }
      }
      EXPECT_NEAR(covered, patches[i].width(), 1e-6) << "wall " << i << " rx " << rx;
    }
    EXPECT_GE(plan.min_covered_percent, 99.9) << rx;
  }
}

TEST(RoomCoverage, ReflexCornerGetsNoCornerStand)
{
  // L-shaped room: (2, 2) is a reflex corner, the other five are convex
  const std::vector<Eigen::Vector2d> outline = {
    {0, 0}, {4, 0}, {4, 2}, {2, 2}, {2, 3}, {0, 3}, {0, 0}};
  const auto patches = makeFacetedWall(outline, 0.0, 2.6, WorkingSide::kLeft, 0);
  ASSERT_EQ(patches.size(), 6U);
  auto o = options();
  const auto plan = planRoomCoverage(patches, contactTool(), o);
  ASSERT_TRUE(plan.success) << plan.message;
  size_t corner_stands = 0;
  for (const auto & s : plan.stands) {
    if (!s.corner) {continue;}
    ++corner_stands;
    // the reflex corner joins walls 2 (from (4,2) to (2,2)) and 3 (from (2,2) to (2,3))
    ASSERT_EQ(s.columns.size(), 2U);
    const size_t a = s.columns[0].patch_index, b = s.columns[1].patch_index;
    EXPECT_FALSE((a == 2 && b == 3) || (a == 3 && b == 2));
  }
  EXPECT_GE(corner_stands, 1U);   // the convex corners still get theirs
  EXPECT_TRUE(checkRoomPlan(plan, patches, contactTool(), o).empty());
  for (const auto & acc : plan.accounts) {EXPECT_GE(acc.covered_percent, 99.9);}
}

TEST(RoomCoverage, CheckUsesTheReachMargin)
{
  const auto patches = room();
  auto o = options();
  const auto plan = planRoomCoverage(patches, contactTool(), o);
  ASSERT_TRUE(plan.success) << plan.message;
  EXPECT_TRUE(checkRoomPlan(plan, patches, contactTool(), o).empty());
  // a larger margin than the plan was made with must make the check fail: the planner packs
  // columns up to the reach window less its margin
  o.reach.reach_margin_m = 0.2;
  EXPECT_FALSE(checkRoomPlan(plan, patches, contactTool(), o).empty());
}
