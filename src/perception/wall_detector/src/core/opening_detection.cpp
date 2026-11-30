#include <algorithm>
#include <cmath>
#include <queue>

#include "wall_detector/core/wall_detection.hpp"

namespace wall_detector
{

using scene_model::Vec3;

std::vector<WallOpeningRect> detectOpenings(
  const scene_model::PlaneFit & fit, const std::vector<Vec3> & points, const OpeningDetectionParams & params)
{
  std::vector<WallOpeningRect> out;
  const double cell = params.cell_m;
  const double width = fit.u_max - fit.u_min;
  const double height = fit.v_max - fit.v_min;
  if (cell <= 0.0 || width <= 0.0 || height <= 0.0) {
    return out;
  }
  const int nu = static_cast<int>(std::ceil(width / cell));
  const int nv = static_cast<int>(std::ceil(height / cell));
  if (nu < 3 || nv < 3 || static_cast<long long>(nu) * nv > 4000000LL) {
    return out;
  }

  struct UV {double u, v;};
  std::vector<UV> uv;
  uv.reserve(points.size());
  std::vector<size_t> count(static_cast<size_t>(nu) * nv, 0);
  auto cellIndex = [&](double x, int n, double lo) {
      return std::clamp(static_cast<int>(std::floor((x - lo) / cell)), 0, n - 1);
    };
  for (const auto & p : points) {
    const Vec3 d = p - fit.origin;
    const UV q{d.dot(fit.u), d.dot(fit.v)};
    if (q.u < fit.u_min || q.u > fit.u_max || q.v < fit.v_min || q.v > fit.v_max) {
      continue;
    }
    uv.push_back(q);
    ++count[static_cast<size_t>(cellIndex(q.v, nv, fit.v_min)) * nu + cellIndex(q.u, nu, fit.u_min)];
  }
  auto empty = [&](int i, int j) {
      return count[static_cast<size_t>(j) * nu + i] < params.min_points_per_cell;
    };

  std::vector<char> seen(count.size(), 0);
  for (int j0 = 0; j0 < nv; ++j0) {
    for (int i0 = 0; i0 < nu; ++i0) {
      if (seen[static_cast<size_t>(j0) * nu + i0] || !empty(i0, j0)) {
        continue;
      }
      int i_lo = i0, i_hi = i0, j_lo = j0, j_hi = j0;
      size_t cells = 0;
      std::queue<std::pair<int, int>> q;
      q.push({i0, j0});
      seen[static_cast<size_t>(j0) * nu + i0] = 1;
      while (!q.empty()) {
        const auto [i, j] = q.front();
        q.pop();
        ++cells;
        i_lo = std::min(i_lo, i); i_hi = std::max(i_hi, i);
        j_lo = std::min(j_lo, j); j_hi = std::max(j_hi, j);
        const int di[4] = {1, -1, 0, 0}, dj[4] = {0, 0, 1, -1};
        for (int k = 0; k < 4; ++k) {
          const int a = i + di[k], b = j + dj[k];
          if (a < 0 || b < 0 || a >= nu || b >= nv || seen[static_cast<size_t>(b) * nu + a] || !empty(a, b)) {
            continue;
          }
          seen[static_cast<size_t>(b) * nu + a] = 1;
          q.push({a, b});
        }
      }
      const int w_cells = i_hi - i_lo + 1, h_cells = j_hi - j_lo + 1;
      if (w_cells * cell < params.min_size_m || h_cells * cell < params.min_size_m) {
        continue;
      }
      if (static_cast<double>(cells) < params.min_fill * w_cells * h_cells) {
        continue;
      }
      const bool touches = i_lo == 0 || j_lo == 0 || i_hi == nu - 1 || j_hi == nv - 1;
      if (touches && !params.allow_edge_openings) {
        continue;
      }
      if (w_cells == nu || h_cells == nv) {
        continue;  // spans the whole wall: a gap, not a hole in it
      }
      // Cell bounding box, then snap each side to the nearest point just outside it (within one cell).
      double u0 = fit.u_min + i_lo * cell, u1 = std::min(fit.u_min + (i_hi + 1) * cell, fit.u_max);
      double v0 = fit.v_min + j_lo * cell, v1 = std::min(fit.v_min + (j_hi + 1) * cell, fit.v_max);
      const double cu0 = u0, cu1 = u1, cv0 = v0, cv1 = v1;
      for (const auto & p : uv) {
        if (p.v >= cv0 && p.v <= cv1) {
          if (p.u < cu0 && p.u >= cu0 - cell && i_lo > 0) {u0 = std::max(u0 == cu0 ? p.u : u0, p.u);}
          if (p.u > cu1 && p.u <= cu1 + cell && i_hi < nu - 1) {u1 = std::min(u1 == cu1 ? p.u : u1, p.u);}
        }
        if (p.u >= cu0 && p.u <= cu1) {
          if (p.v < cv0 && p.v >= cv0 - cell && j_lo > 0) {v0 = std::max(v0 == cv0 ? p.v : v0, p.v);}
          if (p.v > cv1 && p.v <= cv1 + cell && j_hi < nv - 1) {v1 = std::min(v1 == cv1 ? p.v : v1, p.v);}
        }
      }
      WallOpeningRect r;
      r.name = "scan_hole";
      r.origin = "scan";
      r.u_min = u0; r.u_max = u1; r.v_min = v0; r.v_max = v1;
      out.push_back(std::move(r));
    }
  }
  return out;
}

}  // namespace wall_detector
