#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include <nlohmann/json.hpp>

#include "wall_detector/core/wall_detection.hpp"

using scene_model::Vec3;
using wall_detector::detectOpenings;
using wall_detector::detectWall;

namespace
{
struct Hole {double y0, y1, z0, z1;};

// Wall x = 0.98 (normal -x toward the robot), y in [-1, 1], z in [0, 2.5], ~1 cm sampling (random),
// range noise 3 mm, with rectangular holes (no points) at the given y / z ranges.
std::vector<Vec3> wallWithHoles(const std::vector<Hole> & holes, unsigned seed, int n = 30000)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> uy(-1.0, 1.0), uz(0.0, 2.5);
  std::normal_distribution<double> noise(0.0, 0.003);
  std::vector<Vec3> pts;
  while (static_cast<int>(pts.size()) < n) {
    const double y = uy(rng), z = uz(rng);
    bool in_hole = false;
    for (const auto & h : holes) {
      in_hole = in_hole || (y > h.y0 && y < h.y1 && z > h.z0 && z < h.z1);
    }
    if (!in_hole) {
      pts.emplace_back(0.98 + noise(rng), y, z);
    }
  }
  return pts;
}
const Vec3 kEye(0.1, 0.0, 1.2);

// (u, v) -> (y, z): u runs along y (sign depends on the fit), v up. Compare in world terms.
void worldBox(const scene_model::PlaneFit & fit, const wall_detector::WallOpeningRect & r, double * y0, double * y1,
  double * z0, double * z1)
{
  double ys[2], zs[2];
  int k = 0;
  for (const double u : {r.u_min, r.u_max}) {
    const Vec3 p = fit.origin + u * fit.u + r.v_min * fit.v;
    ys[k] = p.y();
    ++k;
  }
  zs[0] = (fit.origin + r.v_min * fit.v).z();
  zs[1] = (fit.origin + r.v_max * fit.v).z();
  *y0 = std::min(ys[0], ys[1]); *y1 = std::max(ys[0], ys[1]);
  *z0 = std::min(zs[0], zs[1]); *z1 = std::max(zs[0], zs[1]);
}
}  // namespace

TEST(OpeningDetection, FindsAWindowAndADoorToTheFloor)
{
  const Hole window{-0.3, 0.2, 1.0, 1.8}, door{0.5, 0.9, 0.0, 2.0};
  const auto pts = wallWithHoles({window, door}, 1);
  const auto det = detectWall(pts, kEye);
  ASSERT_TRUE(det.has_value());
  const auto found = detectOpenings(det->fit, det->inlier_points);
  ASSERT_EQ(found.size(), 2u);
  int matched = 0;
  for (const auto & r : found) {
    double y0, y1, z0, z1;
    worldBox(det->fit, r, &y0, &y1, &z0, &z1);
    for (const auto & h : {window, door}) {
      if (std::abs(y0 - h.y0) < 0.03 && std::abs(y1 - h.y1) < 0.03 && std::abs(z0 - h.z0) < 0.03 &&
        std::abs(z1 - h.z1) < 0.03)
      {
        ++matched;
      }
    }
  }
  EXPECT_EQ(matched, 2);
}

TEST(OpeningDetection, SolidWallHasNoOpenings)
{
  const auto det = detectWall(wallWithHoles({}, 2), kEye);
  ASSERT_TRUE(det.has_value());
  EXPECT_TRUE(detectOpenings(det->fit, det->inlier_points).empty());
}

TEST(OpeningDetection, SmallHolesAndNonRectangularOnesAreIgnored)
{
  const auto det = detectWall(wallWithHoles({{0.0, 0.1, 1.0, 1.1}}, 3), kEye);  // 10 cm x 10 cm
  ASSERT_TRUE(det.has_value());
  EXPECT_TRUE(detectOpenings(det->fit, det->inlier_points).empty());

  // A triangle (right-angle corner cut): fill 50 %, not a rectangle.
  std::mt19937 rng(4);
  std::uniform_real_distribution<double> uy(-1.0, 1.0), uz(0.0, 2.5);
  std::vector<Vec3> pts;
  while (pts.size() < 30000) {
    const double y = uy(rng), z = uz(rng);
    const bool tri = y > -0.4 && y < 0.4 && z > 0.8 && z < 1.6 && (y + 0.4) / 0.8 + (z - 0.8) / 0.8 < 1.0;
    if (!tri) {
      pts.emplace_back(0.98, y, z);
    }
  }
  const auto det2 = detectWall(pts, kEye);
  ASSERT_TRUE(det2.has_value());
  EXPECT_TRUE(detectOpenings(det2->fit, det2->inlier_points).empty());
}

TEST(OpeningDetection, AFullHeightGapIsNotAnOpening)
{
  const auto det = detectWall(wallWithHoles({{-0.2, 0.3, -1.0, 4.0}}, 5), kEye);  // strip through the whole wall
  ASSERT_TRUE(det.has_value());
  EXPECT_TRUE(detectOpenings(det->fit, det->inlier_points).empty());
}

TEST(OpeningDetection, ScanOpeningsGoIntoTheSceneJsonTheLoaderReads)
{
  const auto det = detectWall(wallWithHoles({{-0.3, 0.2, 1.0, 1.8}}, 6), kEye);
  ASSERT_TRUE(det.has_value());
  const auto found = detectOpenings(det->fit, det->inlier_points);
  ASSERT_EQ(found.size(), 1u);
  const auto scene = wall_detector::wallSceneJson(det->fit, 3, "odom", "t", found);
  ASSERT_EQ(scene["openings"].size(), 1u);
  const auto & o = scene["openings"][0];
  EXPECT_EQ(o["parent_wall"], 3);
  EXPECT_EQ(o["id"], 0);
  EXPECT_EQ(o["origin"], "scan");
  ASSERT_EQ(o["uv_on_wall"]["u"].size(), 2u);
  ASSERT_EQ(o["uv_on_wall"]["v"].size(), 2u);
  EXPECT_NEAR(o["uv_on_wall"]["u"][1].get<double>() - o["uv_on_wall"]["u"][0].get<double>(), 0.5, 0.05);
  EXPECT_NEAR(o["uv_on_wall"]["v"][1].get<double>() - o["uv_on_wall"]["v"][0].get<double>(), 0.8, 0.05);
}

TEST(OpeningJson, DuplicatesAreSkippedByOverlap)
{
  nlohmann::json scene;
  wall_detector::WallOpeningRect a;
  a.kind = "window"; a.origin = "prior"; a.u_min = 0; a.u_max = 1; a.v_min = 1; a.v_max = 2;
  EXPECT_EQ(wall_detector::appendOpenings(scene, 0, {a}, false), 1u);
  wall_detector::WallOpeningRect same = a;  // the scan's version, 2 cm off
  same.u_min = 0.02; same.u_max = 1.02; same.origin = "scan";
  wall_detector::WallOpeningRect other = a;
  other.u_min = 3; other.u_max = 3.8; other.origin = "scan";
  EXPECT_EQ(wall_detector::appendOpenings(scene, 0, {same, other}), 1u);
  ASSERT_EQ(scene["openings"].size(), 2u);
  EXPECT_EQ(scene["openings"][1]["id"], 1);
  EXPECT_EQ(scene["openings"][1]["origin"], "scan");
}
