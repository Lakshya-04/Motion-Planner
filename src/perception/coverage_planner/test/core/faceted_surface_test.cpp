#include <gtest/gtest.h>

#include <cmath>

#include "coverage_planner/core/faceted_surface.hpp"

using namespace coverage_planner;  // NOLINT

namespace
{
ToolCoverageProfile contactTool()
{
  ToolCoverageProfile t;
  t.name = "wipe";
  t.task.contact = true;
  t.task.standoff_m = 0.0;
  t.coverage.swath_m = 0.3;
  t.coverage.overlap_pct = 20.0;
  t.coverage.sweep_direction = "vertical";
  t.coverage.obstacle_inflation_radius_m = 0.1;
  t.coverage.passes = {PassVariant{}};
  return t;
}

FacetedCoverageOptions options()
{
  FacetedCoverageOptions o;
  o.coverage.resolution = 0.05;
  return o;
}

Eigen::Vector3d toVec(const Pose & p)
{
  return Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
}

/// Every pose of every panel lies on its own facet plane (standoff 0), inside its extent.
void expectPosesOnPanels(const FacetedCoveragePlan & plan)
{
  for (const auto & panel : plan.panels) {
    ASSERT_FALSE(panel.coverage.final_plan.path.poses.empty());
    for (const auto & ps : panel.coverage.final_plan.path.poses) {
      const Eigen::Vector3d uvn = panel.patch.project(toVec(ps.pose));
      EXPECT_NEAR(uvn.z(), 0.0, 1e-6);
      EXPECT_TRUE(panel.patch.contains(uvn.x(), uvn.y(), 1e-6));
    }
  }
}
}  // namespace

TEST(FacetedSurface, OnePatchPerSegmentWithNormalsOnTheWorkingSide)
{
  // Corner of 120 degrees in plan: along +x for 2 m, then turning left by 60 degrees.
  const double a = 60.0 * M_PI / 180.0;
  const std::vector<Eigen::Vector2d> poly = {
    {0, 0}, {2, 0}, {2 + 2 * std::cos(a), 2 * std::sin(a)}};
  const auto right = makeFacetedWall(poly, 0.0, 1.5, WorkingSide::kRight, 10);
  ASSERT_EQ(right.size(), 2u);
  EXPECT_EQ(right[0].id, 10u);
  EXPECT_EQ(right[1].id, 11u);
  EXPECT_NEAR(right[0].normal.y(), -1.0, 1e-9);  // right of +x is -y
  EXPECT_NEAR(right[0].width(), 2.0, 1e-9);
  EXPECT_NEAR(right[0].height(), 1.5, 1e-9);
  EXPECT_NEAR(right[0].u.cross(right[0].v).dot(right[0].normal), 1.0, 1e-9);
  const auto left = makeFacetedWall(poly, 0.0, 1.5, WorkingSide::kLeft);
  EXPECT_NEAR(left[0].normal.y(), 1.0, 1e-9);
  EXPECT_NEAR(left[0].u.cross(left[0].v).dot(left[0].normal), 1.0, 1e-9);
  // The patch rectangle still covers the segment ends in world space.
  EXPECT_NEAR((left[0].point(0, 0) - Eigen::Vector3d(2, 0, 0)).norm(), 0.0, 1e-9);
  EXPECT_NEAR((left[0].point(2, 0) - Eigen::Vector3d(0, 0, 0)).norm(), 0.0, 1e-9);
}

TEST(FacetedSurface, InvalidInputThrows)
{
  EXPECT_THROW(makeFacetedWall({{0, 0}}, 0, 1, WorkingSide::kLeft), std::invalid_argument);
  EXPECT_THROW(
    makeFacetedWall({{0, 0}, {1, 0}}, 1, 1, WorkingSide::kLeft), std::invalid_argument);
  EXPECT_THROW(
    makeFacetedWall({{0, 0}, {0, 0}}, 0, 1, WorkingSide::kLeft), std::invalid_argument);
}

TEST(FacetedSurface, TwoFacetCornerOf120DegreesInside)
{
  const double a = 60.0 * M_PI / 180.0;
  const std::vector<Eigen::Vector2d> poly = {
    {0, 0}, {2, 0}, {2 + 2 * std::cos(a), 2 * std::sin(a)}};
  // Turning left puts the left side on the inside of the fold (a 120 degree wedge).
  const auto inside = makeFacetedWall(poly, 0.0, 1.5, WorkingSide::kLeft);
  const auto facets = makeFacetedWall(poly, 0.0, 1.5, WorkingSide::kRight);
  const auto plan = planFacetedCoverage(inside, contactTool(), options());
  ASSERT_TRUE(plan.success) << plan.message;
  ASSERT_EQ(plan.panels.size(), 2u);
  ASSERT_EQ(plan.transitions.size(), 1u);
  expectPosesOnPanels(plan);
  const auto & t = plan.transitions[0];
  EXPECT_TRUE(t.concave);
  EXPECT_NEAR(t.dihedral_deg, 120.0, 1e-6);
  EXPECT_TRUE(t.chord_clear);
  // Retract is exactly retract_m off the first panel, approach retract_m off the second.
  EXPECT_NEAR(plan.panels[0].patch.project(toVec(t.retract)).z(), 0.15, 1e-6);
  EXPECT_NEAR(plan.panels[1].patch.project(toVec(t.approach)).z(), 0.15, 1e-6);

  // The other side of the same fold is the outside of a 240 degree wedge.
  const auto outside = planFacetedCoverage(facets, contactTool(), options());
  ASSERT_TRUE(outside.success) << outside.message;
  EXPECT_FALSE(outside.transitions[0].concave);
  EXPECT_NEAR(outside.transitions[0].dihedral_deg, 240.0, 1e-6);
}

TEST(FacetedSurface, StartHintReversesTheTraversal)
{
  const std::vector<Eigen::Vector2d> poly = {{0, 0}, {2, 0}, {2, 2}};
  const auto facets = makeFacetedWall(poly, 0.0, 1.0, WorkingSide::kLeft);
  FacetedCoverageOptions o = options();
  auto fwd = planFacetedCoverage(facets, contactTool(), o);
  ASSERT_TRUE(fwd.success) << fwd.message;
  EXPECT_EQ(fwd.panels[0].facet_index, 0u);
  o.use_start_hint = true;
  o.start_hint = Eigen::Vector2d(2.0, 2.5);  // near the far end of the polyline
  auto rev = planFacetedCoverage(facets, contactTool(), o);
  ASSERT_TRUE(rev.success) << rev.message;
  EXPECT_EQ(rev.panels[0].facet_index, 1u);
  EXPECT_EQ(rev.panels[1].facet_index, 0u);
  EXPECT_NEAR(rev.transitions[0].dihedral_deg, 90.0, 1e-6);
}

TEST(FacetedSurface, ThreeFacetBay)
{
  // A bay 3 m wide and 1.5 m deep, worked from inside: the polyline runs around the bay with
  // the open side on its left (counter-clockwise).
  const std::vector<Eigen::Vector2d> poly = {{0, 1.5}, {0, 0}, {3, 0}, {3, 1.5}};
  const auto facets = makeFacetedWall(poly, 0.0, 1.2, WorkingSide::kLeft, 1);
  ASSERT_EQ(facets.size(), 3u);
  const auto plan = planFacetedCoverage(facets, contactTool(), options());
  ASSERT_TRUE(plan.success) << plan.message;
  ASSERT_EQ(plan.panels.size(), 3u);
  ASSERT_EQ(plan.transitions.size(), 2u);
  expectPosesOnPanels(plan);
  for (const auto & t : plan.transitions) {
    EXPECT_TRUE(t.concave);
    EXPECT_NEAR(t.dihedral_deg, 90.0, 1e-6);
    EXPECT_TRUE(t.chord_clear);
  }
  // Panel normals point into the bay: -x wall faces +x, back wall faces +y, +x wall faces -x.
  EXPECT_NEAR(plan.panels[0].patch.normal.x(), 1.0, 1e-9);
  EXPECT_NEAR(plan.panels[1].patch.normal.y(), 1.0, 1e-9);
  EXPECT_NEAR(plan.panels[2].patch.normal.x(), -1.0, 1e-9);
  // Each panel was planned in its own frame: distinct ids, all with strokes.
  EXPECT_EQ(plan.panels[0].patch.id, 1u);
  EXPECT_EQ(plan.panels[2].patch.id, 3u);
  for (const auto & p : plan.panels) {EXPECT_FALSE(p.coverage.final_plan.segments.empty());}
}

TEST(FacetedSurface, ExteriorCornerChordIsCheckedAgainstBothFacets)
{
  // Same bay worked from the outside: the chord between retract points still clears the
  // facets because both ends sit off their own facet.
  const std::vector<Eigen::Vector2d> poly = {{0, 1.5}, {0, 0}, {3, 0}, {3, 1.5}};
  const auto facets = makeFacetedWall(poly, 0.0, 1.2, WorkingSide::kRight);
  const auto plan = planFacetedCoverage(facets, contactTool(), options());
  ASSERT_TRUE(plan.success) << plan.message;
  for (const auto & t : plan.transitions) {
    EXPECT_FALSE(t.concave);
    EXPECT_NEAR(t.dihedral_deg, 270.0, 1e-6);
  }
}

TEST(FacetedSurface, DisjointFacetsAreRefused)
{
  auto a = makeFacetedWall({{0, 0}, {1, 0}}, 0.0, 1.0, WorkingSide::kLeft);
  auto b = makeFacetedWall({{5, 5}, {6, 5}}, 0.0, 1.0, WorkingSide::kLeft);
  a.push_back(b[0]);
  const auto plan = planFacetedCoverage(a, contactTool(), options());
  EXPECT_FALSE(plan.success);
  EXPECT_NE(plan.message.find("do not share"), std::string::npos);
  EXPECT_FALSE(planFacetedCoverage({}, contactTool(), options()).success);
}
