// Openings (doors, windows, holes) in a wall: rectangles in the wall's (u, v) frame, from the prior
// map loader or from detection. Coverage must not run strokes over them. Pure core: no ROS, no PCL.
#pragma once

#include <vector>

#include "coverage_planner/core/types.hpp"

namespace coverage_planner
{

/// A rectangular opening through a wall, in the wall's (u, v) frame (metres).
struct WallOpening
{
  uint32_t id{0};
  uint32_t parent_wall{0};
  double u_min{0.0};
  double u_max{0.0};
  double v_min{0.0};
  double v_max{0.0};
};

/// A 2D point or stroke end in the wall's (u, v) frame.
struct UvPoint
{
  double u{0.0};
  double v{0.0};
};

/// One piece of a stroke that survived the openings.
struct UvSegment
{
  UvPoint a;
  UvPoint b;
};

/// The opening grown by `margin_m` on every side (margin < 0 is treated as 0) and with its bounds
/// ordered; an opening given with swapped bounds is accepted.
WallOpening inflateOpening(const WallOpening & opening, double margin_m);

/// Converts the openings of `wall` into flush obstacle regions (height 0) for the rasterizer:
/// inflated by `margin_m`, clamped to the wall extent. Openings of other walls, empty ones and ones
/// fully outside the wall are dropped. Ids are kept.
std::vector<ObstacleRegion> openingsToObstacles(
  const WallPlane & wall, const std::vector<WallOpening> & openings, double margin_m);

/// Splits the stroke a-b around the openings (each grown by `margin_m`): returns the parts of the
/// stroke outside every opening, in travel order, dropping pieces shorter than `min_length_m`.
/// A stroke that merely grazes an opening's edge is kept. Empty when nothing survives.
std::vector<UvSegment> splitStrokeAroundOpenings(
  const UvPoint & a, const UvPoint & b, const std::vector<WallOpening> & openings,
  double margin_m, double min_length_m = 0.0);

}  // namespace coverage_planner
