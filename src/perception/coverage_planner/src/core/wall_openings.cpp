#include "coverage_planner/core/wall_openings.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace coverage_planner
{

WallOpening inflateOpening(const WallOpening & opening, double margin_m)
{
  const double m = std::max(0.0, margin_m);
  WallOpening o = opening;
  o.u_min = std::min(opening.u_min, opening.u_max) - m;
  o.u_max = std::max(opening.u_min, opening.u_max) + m;
  o.v_min = std::min(opening.v_min, opening.v_max) - m;
  o.v_max = std::max(opening.v_min, opening.v_max) + m;
  return o;
}

std::vector<ObstacleRegion> openingsToObstacles(
  const WallPlane & wall, const std::vector<WallOpening> & openings, double margin_m)
{
  std::vector<ObstacleRegion> out;
  for (const auto & opening : openings) {
    if (opening.parent_wall != wall.id) {
      continue;
    }
    const auto o = inflateOpening(opening, margin_m);
    ObstacleRegion r;
    r.id = o.id;
    r.parent_wall = o.parent_wall;
    r.u_min = std::max(o.u_min, wall.u_min);
    r.u_max = std::min(o.u_max, wall.u_max);
    r.v_min = std::max(o.v_min, wall.v_min);
    r.v_max = std::min(o.v_max, wall.v_max);
    r.height_m = 0.0;
    if (r.u_max > r.u_min && r.v_max > r.v_min) {
      out.push_back(r);
    }
  }
  return out;
}

std::vector<UvSegment> splitStrokeAroundOpenings(
  const UvPoint & a, const UvPoint & b, const std::vector<WallOpening> & openings,
  double margin_m, double min_length_m)
{
  const double du = b.u - a.u;
  const double dv = b.v - a.v;
  const double length = std::hypot(du, dv);

  // Open parameter intervals (t0, t1) of the stroke strictly inside an opening (slab clipping).
  std::vector<std::pair<double, double>> cuts;
  for (const auto & opening : openings) {
    const auto o = inflateOpening(opening, margin_m);
    double t0 = 0.0;
    double t1 = 1.0;
    bool inside = true;
    const double lo[2] = {o.u_min, o.v_min};
    const double hi[2] = {o.u_max, o.v_max};
    const double p[2] = {a.u, a.v};
    const double d[2] = {du, dv};
    for (int k = 0; k < 2 && inside; ++k) {
      if (std::abs(d[k]) < 1e-12) {
        // Parallel to this slab: inside only strictly between the bounds (an edge graze stays).
        inside = p[k] > lo[k] && p[k] < hi[k];
      } else {
        double ta = (lo[k] - p[k]) / d[k];
        double tb = (hi[k] - p[k]) / d[k];
        if (ta > tb) {
          std::swap(ta, tb);
        }
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
        inside = t1 > t0;
      }
    }
    if (inside && t1 > t0) {
      cuts.emplace_back(t0, t1);
    }
  }
  std::sort(cuts.begin(), cuts.end());

  std::vector<std::pair<double, double>> keep;
  double cursor = 0.0;
  for (const auto & c : cuts) {
    if (c.first > cursor) {
      keep.emplace_back(cursor, c.first);
    }
    cursor = std::max(cursor, c.second);
  }
  if (cursor < 1.0) {
    keep.emplace_back(cursor, 1.0);
  }

  std::vector<UvSegment> out;
  for (const auto & k : keep) {
    if ((k.second - k.first) * length < std::max(min_length_m, 1e-9)) {
      continue;
    }
    out.push_back({{a.u + du * k.first, a.v + dv * k.first},
        {a.u + du * k.second, a.v + dv * k.second}});
  }
  return out;
}

}  // namespace coverage_planner
