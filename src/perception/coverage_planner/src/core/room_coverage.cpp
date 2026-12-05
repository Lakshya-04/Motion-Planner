#include "coverage_planner/core/room_coverage.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>

#include "coverage_planner/core/coverage_verification.hpp"

namespace coverage_planner
{

namespace
{
using Vec2 = Eigen::Vector2d;
constexpr double kEps = 1e-9;

struct Seg
{
  Vec2 a;
  Vec2 b;
};

double distPointSeg(const Vec2 & p, const Seg & s)
{
  const Vec2 d = s.b - s.a;
  const double l2 = d.squaredNorm();
  const double t = l2 < kEps ? 0.0 : std::clamp((p - s.a).dot(d) / l2, 0.0, 1.0);
  return (p - (s.a + t * d)).norm();
}

// Crossing number over an unordered segment set: the segments of a closed outline.
bool insideOutline(const Vec2 & p, const std::vector<Seg> & segs)
{
  int crossings = 0;
  for (const auto & s : segs) {
    const bool a_above = s.a.y() > p.y(), b_above = s.b.y() > p.y();
    if (a_above == b_above) {continue;}
    const double x = s.a.x() + (p.y() - s.a.y()) * (s.b.x() - s.a.x()) / (s.b.y() - s.a.y());
    if (x > p.x()) {++crossings;}
  }
  return crossings % 2 == 1;
}

bool isVerticalWall(const SurfacePatch & p)
{
  return p.kind == SurfaceKind::kWall && std::abs(p.normal.z()) < 0.05;
}

struct Geometry
{
  std::vector<Seg> walls;
  std::vector<RoomObstacle2D> obstacles;
  double keep{0.45};  ///< Footprint radius + clearance.

  bool allowed(const Vec2 & p) const
  {
    if (!insideOutline(p, walls)) {return false;}
    for (const auto & s : walls) {
      if (distPointSeg(p, s) < keep - 1e-7) {return false;}
    }
    for (const auto & o : obstacles) {
      const double dx = std::max({o.x_min - p.x(), 0.0, p.x() - o.x_max});
      const double dy = std::max({o.y_min - p.y(), 0.0, p.y() - o.y_max});
      if (std::hypot(dx, dy) < keep - 1e-7) {return false;}
    }
    return true;
  }
};

Geometry makeGeometry(const std::vector<SurfacePatch> & patches, const RoomCoverageOptions & o)
{
  Geometry g;
  g.keep = o.reach.footprint_radius_m + o.reach.wall_clearance_m;
  g.obstacles = o.obstacles;
  for (const auto & p : patches) {
    if (!isVerticalWall(p)) {continue;}
    const Eigen::Vector3d a = p.point(p.u_min, p.v_min), b = p.point(p.u_max, p.v_min);
    g.walls.push_back({a.head<2>(), b.head<2>()});
  }
  return g;
}

struct ReachModel
{
  double h_lo{0.0};
  double h_hi{0.0};
  double radius{0.0};
  double margin{0.0};

  explicit ReachModel(const RoomReach & r)
  : h_lo(r.lift_min_m + r.arm_mount_offset_z), h_hi(r.lift_max_m + r.arm_mount_offset_z),
    radius(r.arm_reach_m), margin(r.reach_margin_m) {}

  // Vertical distance from the nearest shoulder height the lift can give to the height z.
  double dz(double z) const {return std::max({0.0, z - h_hi, h_lo - z});}

  // Horizontal radius reached at tool height z with the tool point `d` away horizontally in the
  // other direction (0 for a horizontal surface); negative when out of reach.
  double halfExtent(double d, double z_worst_dz) const
  {
    const double arg = radius * radius - d * d - z_worst_dz * z_worst_dz;
    return arg <= 0.0 ? -1.0 : std::sqrt(arg) - margin;
  }
};

double snapUp(double a, double base, double res)
{
  return base + std::ceil((a - base) / res - 1e-6) * res;
}
double snapDown(double a, double base, double res)
{
  return base + std::floor((a - base) / res + 1e-6) * res;
}

double toolStandoff(const ToolCoverageProfile & tool)
{
  return tool.task.contact ? 0.0 : std::max(0.0, tool.task.standoff_m);
}

// True when every corner of the column is within reach of a stand at `xy`, with the same window
// (and margin) the planner uses: a wall column by its offset along the wall, a ceiling or floor
// column by its horizontal distance.
bool columnReachable(
  const SurfacePatch & p, const StandColumns & c, const Vec2 & xy, const ReachModel & reach,
  double standoff)
{
  const Vec2 n = p.normal.head<2>();
  const Vec2 nh = n.norm() > 1e-9 ? Vec2(n.normalized()) : Vec2(Vec2::UnitX());
  const Vec2 th(-nh.y(), nh.x());
  for (const double u : {c.u_min, c.u_max}) {
    for (const double v : {c.v_min, c.v_max}) {
      const Eigen::Vector3d w = p.point(u, v, standoff);
      const Vec2 d = w.head<2>() - xy;
      const double dz = reach.dz(w.z());
      if (p.kind == SurfaceKind::kWall) {
        const double along = std::abs(d.dot(th)), perp = std::abs(d.dot(nh));
        if (along > reach.halfExtent(perp, dz) + 1e-6) {return false;}
      } else if (d.norm() > reach.halfExtent(0.0, dz) + 1e-6) {
        return false;
      }
    }
  }
  return true;
}

struct WallInfo
{
  bool usable{false};
  double s{0.0};         ///< Stand distance from the wall.
  double w{0.0};         ///< Half width of the column window.
  double own_lo{0.0};    ///< Columns below this u belong to the corner stand at the u_min end.
  double own_hi{0.0};    ///< Columns above this u belong to the corner stand at the u_max end.
  Vec2 n{Vec2::UnitX()}; ///< Horizontal inward normal.
};

struct Builder
{
  const std::vector<SurfacePatch> & patches;
  const ToolCoverageProfile & tool;
  const RoomCoverageOptions & opt;
  Geometry geom;
  ReachModel reach;
  double res;
  double standoff;
  std::vector<RoomStand> wall_stands;
  std::vector<RoomStand> floor_stands;
  std::vector<RoomStand> ceiling_stands;
  std::vector<std::string> patch_message;
  std::vector<double> horizontal_reach;  ///< Per patch: horizontal radius at the tool height.

  Builder(
    const std::vector<SurfacePatch> & p, const ToolCoverageProfile & t, const RoomCoverageOptions & o)
  : patches(p), tool(t), opt(o), geom(makeGeometry(p, o)), reach(o.reach),
    res(o.coverage.resolution), standoff(toolStandoff(t)), patch_message(p.size()),
    horizontal_reach(p.size(), 0.0) {}

  StandColumns column(size_t idx, double u0, double u1, double v0, double v1) const
  {
    StandColumns c;
    c.patch_index = idx;
    c.patch_id = patches[idx].id;
    c.kind = patches[idx].kind;
    c.u_min = u0; c.u_max = u1; c.v_min = v0; c.v_max = v1;
    c.sub_patch = patches[idx];
    c.sub_patch.u_min = u0; c.sub_patch.u_max = u1;
    c.sub_patch.v_min = v0; c.sub_patch.v_max = v1;
    return c;
  }

  WallInfo wallInfo(size_t idx) const
  {
    const SurfacePatch & p = patches[idx];
    WallInfo wi;
    wi.own_lo = p.u_min;
    wi.own_hi = p.u_max;
    wi.n = p.normal.head<2>().normalized();
    const double keep = geom.keep;
    wi.s = std::max(opt.stand_distance_m, keep) + 1e-3;
    const double d = std::abs(wi.s - standoff);
    const double dzm = std::max(
      reach.dz(p.point(0, p.v_min).z()), reach.dz(p.point(0, p.v_max).z()));
    wi.w = reach.halfExtent(d, dzm);
    wi.usable = wi.w > 0.0;
    return wi;
  }

  Vec2 wallStandXy(size_t idx, const WallInfo & wi, double u) const
  {
    const SurfacePatch & p = patches[idx];
    return p.point(u, 0.5 * (p.v_min + p.v_max)).head<2>() + wi.n * wi.s;
  }

  // A stand for columns [ub, ue] of a wall; splits the interval when no allowed stand reaches it all.
  bool placeWallChunk(size_t idx, const WallInfo & wi, double ub, double ue, int depth)
  {
    const SurfacePatch & p = patches[idx];
    if (ue - ub < kEps) {return true;}
    const double lo = ue - wi.w, hi = ub + wi.w;
    if (lo <= hi + kEps) {
      const double centre = 0.5 * (ub + ue);
      double best_u = 0.0, best_cost = std::numeric_limits<double>::infinity();
      const int n = static_cast<int>(std::floor((hi - lo) / 0.02)) + 1;
      for (int k = 0; k <= n; ++k) {
        const double u = std::min(hi, lo + 0.02 * k);
        const double cost = std::abs(u - centre);
        if (cost < best_cost && geom.allowed(wallStandXy(idx, wi, u))) {best_cost = cost; best_u = u;}
      }
      if (std::isfinite(best_cost)) {
        RoomStand st;
        st.xy = wallStandXy(idx, wi, best_u);
        st.yaw = std::atan2(-wi.n.y(), -wi.n.x());
        st.columns.push_back(column(idx, ub, ue, p.v_min, p.v_max));
        wall_stands.push_back(std::move(st));
        return true;
      }
    }
    if (depth >= 8 || ue - ub < 2.0 * res) {return false;}
    double mid = snapUp(0.5 * (ub + ue), p.u_min, res);
    if (mid <= ub + 0.5 * res || mid >= ue - 0.5 * res) {mid = 0.5 * (ub + ue);}
    return placeWallChunk(idx, wi, ub, mid, depth + 1) && placeWallChunk(idx, wi, mid, ue, depth + 1);
  }

  bool planWallMiddle(size_t idx, const WallInfo & wi)
  {
    const SurfacePatch & p = patches[idx];
    const double a0 = wi.own_lo, a1 = wi.own_hi;
    if (a1 - a0 < kEps) {return true;}
    if (a1 - a0 < 0.5 * res) {
      // a sliver between two corner intervals (or at the end): the neighbouring column takes it
      for (auto & st : wall_stands) {
        for (auto & c : st.columns) {
          if (c.patch_index != idx) {continue;}
          const bool before = std::abs(c.u_max - a0) < 1e-6, after = std::abs(c.u_min - a1) < 1e-6;
          if (!before && !after) {continue;}
          StandColumns ext = c;
          (before ? ext.u_max : ext.u_min) = before ? a1 : a0;
          if (!columnReachable(p, ext, st.xy, reach, standoff)) {continue;}
          c.u_max = ext.u_max; c.u_min = ext.u_min;
          c.sub_patch.u_max = ext.u_max; c.sub_patch.u_min = ext.u_min;
          return true;
        }
      }
      return false;
    }
    const double cap = std::max(2.0 * res, 2.0 * wi.w);
    const int n = std::max(1, static_cast<int>(std::ceil((a1 - a0) / cap - 1e-9)));
    std::vector<double> edge{a0};
    for (int k = 1; k < n; ++k) {
      const double e = std::min(a1, snapUp(a0 + k * (a1 - a0) / n, p.u_min, res));
      // no interior edge within half a cell of the previous edge or of the end: that would be a sliver
      if (e > edge.back() + 0.5 * res && e < a1 - 0.5 * res) {edge.push_back(e);}
    }
    edge.push_back(a1);
    bool ok = true;
    for (size_t k = 0; k + 1 < edge.size(); ++k) {
      ok = placeWallChunk(idx, wi, edge[k], edge[k + 1], 0) && ok;
    }
    return ok;
  }

  struct EndRef
  {
    size_t wall;
    int end;       // 0 = u_min edge, 1 = u_max edge
  };

  Vec2 endXy(size_t idx, int end) const
  {
    const SurfacePatch & p = patches[idx];
    return p.point(end == 0 ? p.u_min : p.u_max, p.v_min).head<2>();
  }

  // Corner stands: one per pair of wall ends meeting within 1 cm. Fills own_lo / own_hi.
  void cornerStands(std::vector<WallInfo> & info)
  {
    std::vector<size_t> walls;
    for (size_t i = 0; i < patches.size(); ++i) {
      if (isVerticalWall(patches[i]) && info[i].usable) {walls.push_back(i);}
    }
    for (const size_t i : walls) {
      for (int ei = 0; ei < 2; ++ei) {
        for (const size_t j : walls) {
          if (j <= i) {continue;}
          for (int ej = 0; ej < 2; ++ej) {
            const Vec2 c = endXy(i, ei);
            if ((endXy(j, ej) - c).norm() > 0.01) {continue;}
            tryCorner(info, i, ei, j, ej, c);
          }
        }
      }
    }
  }

  // Interval of wall `idx` the corner stand at `p` takes from the given end, or an empty one.
  bool cornerInterval(
    size_t idx, int end, const WallInfo & wi, const Vec2 & p, double & ub, double & ue) const
  {
    const SurfacePatch & pt = patches[idx];
    const double us = pt.project(Eigen::Vector3d(p.x(), p.y(), pt.origin.z())).x();
    if (end == 0) {
      if (us - wi.w > pt.u_min + kEps) {return false;}
      ub = pt.u_min;
      ue = std::min(wi.own_hi, snapDown(us + wi.w, pt.u_min, res));
    } else {
      if (us + wi.w < pt.u_max - kEps) {return false;}
      ue = pt.u_max;
      ub = std::max(wi.own_lo, snapUp(us - wi.w, pt.u_min, res));
    }
    return ue - ub >= res - kEps;
  }

  void tryCorner(
    std::vector<WallInfo> & info, size_t i, int ei, size_t j, int ej, const Vec2 & corner)
  {
    const Vec2 &n1 = info[i].n, &n2 = info[j].n;
    const double dot = n1.dot(n2);
    if (dot > 0.9 || dot < -0.5) {return;}  // collinear, or a sharp reflex notch
    // convex corner only: each wall's far end lies on the room side of the other wall
    const Vec2 far_i = endXy(i, 1 - ei), far_j = endXy(j, 1 - ej);
    if ((far_j - corner).dot(n1) < 1e-6 || (far_i - corner).dot(n2) < 1e-6) {return;}
    const double s = std::max(info[i].s, info[j].s);
    const Vec2 p = corner + s * (n1 + n2) / (1.0 + dot);
    if (!geom.allowed(p)) {return;}
    double ib = 0, ie = 0, jb = 0, je = 0;
    // both walls see the stand at distance s; use the larger s for the window of each
    WallInfo wi_i = info[i], wi_j = info[j];
    wi_i.s = s; wi_j.s = s;
    const double dzi = std::max(reach.dz(patches[i].point(0, patches[i].v_min).z()),
        reach.dz(patches[i].point(0, patches[i].v_max).z()));
    const double dzj = std::max(reach.dz(patches[j].point(0, patches[j].v_min).z()),
        reach.dz(patches[j].point(0, patches[j].v_max).z()));
    wi_i.w = reach.halfExtent(std::abs(s - standoff), dzi);
    wi_j.w = reach.halfExtent(std::abs(s - standoff), dzj);
    const bool ok_i = wi_i.w > 0 && cornerInterval(i, ei, wi_i, p, ib, ie);
    const bool ok_j = wi_j.w > 0 && cornerInterval(j, ej, wi_j, p, jb, je);
    if (!ok_i || !ok_j) {return;}  // a stand serving only one wall is no better than a wall stand
    RoomStand st;
    st.xy = p;
    st.corner = true;
    const Vec2 face = -(n1 + n2);
    st.yaw = std::atan2(face.y(), face.x());
    st.columns.push_back(column(i, ib, ie, patches[i].v_min, patches[i].v_max));
    st.columns.push_back(column(j, jb, je, patches[j].v_min, patches[j].v_max));
    (ei == 0 ? info[i].own_lo : info[i].own_hi) = ei == 0 ? ie : ib;
    (ej == 0 ? info[j].own_lo : info[j].own_hi) = ej == 0 ? je : jb;
    wall_stands.push_back(std::move(st));
  }

  // Ceiling / floor.
  bool planHorizontal(size_t idx)
  {
    const SurfacePatch & p = patches[idx];
    const double z_tool = p.point(0, 0).z() + p.normal.z() * standoff;
    const double rh = reach.halfExtent(0.0, reach.dz(z_tool));
    if (rh <= 0.0) {
      patch_message[idx] = "surface is out of lift + arm reach at the tool height";
      return false;
    }
    horizontal_reach[idx] = rh;
    const double W = p.width(), H = p.height();
    int best_nx = 1, best_ny = 1;
    double best_score = std::numeric_limits<double>::infinity();
    for (int nx = 1; nx <= 64; ++nx) {
      for (int ny = 1; ny <= 64; ++ny) {
        const double tw = W / nx, th = H / ny;
        if (tw * tw + th * th > 4.0 * rh * rh) {continue;}
        const double score = nx * ny + 1e-3 * std::max(tw, th);
        if (score < best_score) {best_score = score; best_nx = nx; best_ny = ny;}
      }
    }
    if (!std::isfinite(best_score)) {
      patch_message[idx] = "no tiling within the horizontal reach";
      return false;
    }
    auto edges = [&](double lo, double hi, int n) {
        std::vector<double> e{lo};
        for (int k = 1; k < n; ++k) {
          const double v = std::min(hi, snapUp(lo + k * (hi - lo) / n, lo, res));
          if (v > e.back() + 0.5 * res && v < hi - 0.5 * res) {e.push_back(v);}
        }
        e.push_back(hi);
        return e;
      };
    const auto eu = edges(p.u_min, p.u_max, best_nx), ev = edges(p.v_min, p.v_max, best_ny);
    bool ok = true;
    for (size_t a = 0; a + 1 < eu.size(); ++a) {
      for (size_t b = 0; b + 1 < ev.size(); ++b) {
        ok = placeTile(idx, rh, eu[a], eu[a + 1], ev[b], ev[b + 1], 0) && ok;
      }
    }
    if (!ok) {patch_message[idx] = "a tile has no allowed stand that reaches it";}
    return ok;
  }

  bool placeTile(size_t idx, double rh, double u0, double u1, double v0, double v1, int depth)
  {
    const SurfacePatch & p = patches[idx];
    if (u1 - u0 < kEps || v1 - v0 < kEps) {return true;}
    const Vec2 centre = p.point(0.5 * (u0 + u1), 0.5 * (v0 + v1)).head<2>();
    const Vec2 corners[4] = {
      p.point(u0, v0).head<2>(), p.point(u1, v0).head<2>(), p.point(u1, v1).head<2>(),
      p.point(u0, v1).head<2>()};
    const double step = 0.05;
    const int n = static_cast<int>(std::ceil(rh / step));
    Vec2 best = centre;
    double best_cost = std::numeric_limits<double>::infinity();
    for (int i = -n; i <= n; ++i) {
      for (int j = -n; j <= n; ++j) {
        const Vec2 c = centre + Vec2(i * step, j * step);
        const double cost = (c - centre).squaredNorm();
        if (cost >= best_cost) {continue;}
        bool reaches = true;
        for (const auto & k : corners) {reaches = reaches && (k - c).norm() <= rh;}
        if (reaches && geom.allowed(c)) {best_cost = cost; best = c;}
      }
    }
    if (std::isfinite(best_cost)) {
      RoomStand st;
      st.xy = best;
      st.yaw = 0.0;
      st.columns.push_back(column(idx, u0, u1, v0, v1));
      (p.kind == SurfaceKind::kCeiling ? ceiling_stands : floor_stands).push_back(std::move(st));
      return true;
    }
    if (depth >= 6) {return false;}
    if (u1 - u0 >= v1 - v0) {
      double mid = snapUp(0.5 * (u0 + u1), p.u_min, res);
      if (mid <= u0 + 0.5 * res || mid >= u1 - 0.5 * res) {return false;}
      return placeTile(idx, rh, u0, mid, v0, v1, depth + 1) &&
             placeTile(idx, rh, mid, u1, v0, v1, depth + 1);
    }
    double mid = snapUp(0.5 * (v0 + v1), p.v_min, res);
    if (mid <= v0 + 0.5 * res || mid >= v1 - 0.5 * res) {return false;}
    return placeTile(idx, rh, u0, u1, v0, mid, depth + 1) &&
           placeTile(idx, rh, u0, u1, mid, v1, depth + 1);
  }
};

double pathLength(const std::vector<RoomStand> & s, const std::vector<size_t> & order, const Vec2 * from)
{
  double l = 0.0;
  for (size_t k = 0; k < order.size(); ++k) {
    if (k == 0) {
      if (from) {l += (s[order[0]].xy - *from).norm();}
    } else {
      l += (s[order[k]].xy - s[order[k - 1]].xy).norm();
    }
  }
  return l;
}

// Nearest neighbour from `from` (or the lowest-left stand), then 2-opt on the open path.
std::vector<size_t> orderStands(const std::vector<RoomStand> & s, const Vec2 * from)
{
  const size_t n = s.size();
  std::vector<size_t> order;
  if (n == 0) {return order;}
  std::vector<bool> used(n, false);
  size_t cur = 0;
  if (from) {
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < n; ++i) {
      const double d = (s[i].xy - *from).norm();
      if (d < best - kEps) {best = d; cur = i;}
    }
  } else {
    for (size_t i = 1; i < n; ++i) {
      if (std::make_pair(s[i].xy.x(), s[i].xy.y()) < std::make_pair(s[cur].xy.x(), s[cur].xy.y())) {
        cur = i;
      }
    }
  }
  order.push_back(cur);
  used[cur] = true;
  while (order.size() < n) {
    size_t nxt = n;
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < n; ++i) {
      if (used[i]) {continue;}
      const double d = (s[i].xy - s[cur].xy).norm();
      if (d < best - kEps) {best = d; nxt = i;}
    }
    order.push_back(nxt);
    used[nxt] = true;
    cur = nxt;
  }
  bool improved = true;
  for (int pass = 0; improved && pass < 50; ++pass) {
    improved = false;
    for (size_t i = 1; i + 1 < n; ++i) {
      for (size_t j = i + 1; j < n; ++j) {
        std::vector<size_t> cand = order;
        std::reverse(cand.begin() + i, cand.begin() + j + 1);
        if (pathLength(s, cand, from) < pathLength(s, order, from) - 1e-9) {order = cand; improved = true;}
      }
    }
  }
  return order;
}

}  // namespace

bool standAllowedInRoom(
  const std::vector<SurfacePatch> & patches, const RoomCoverageOptions & options, const Vec2 & xy)
{
  return makeGeometry(patches, options).allowed(xy);
}

RoomCoveragePlan planRoomCoverage(
  const std::vector<SurfacePatch> & patches, const ToolCoverageProfile & tool,
  const RoomCoverageOptions & options)
{
  RoomCoveragePlan out;
  const RoomReach & r = options.reach;
  if (!(std::isfinite(r.arm_reach_m) && r.arm_reach_m > 0.0 && std::isfinite(r.footprint_radius_m) &&
    r.footprint_radius_m >= 0.0 && std::isfinite(r.wall_clearance_m) && r.wall_clearance_m >= 0.0 &&
    std::isfinite(r.lift_min_m) && std::isfinite(r.lift_max_m) && r.lift_max_m >= r.lift_min_m &&
    std::isfinite(r.arm_mount_offset_z) && std::isfinite(r.reach_margin_m)))
  {
    out.message = "invalid robot reach or footprint";
    return out;
  }
  if (!(options.coverage.resolution > 0.0 && std::isfinite(options.coverage.resolution))) {
    out.message = "coverage resolution must be positive";
    return out;
  }
  for (const auto & p : patches) {
    if (!(p.u_max > p.u_min && p.v_max > p.v_min)) {
      out.message = "a patch has an empty extent";
      return out;
    }
  }
  Builder b(patches, tool, options);
  if (b.geom.walls.size() < 3) {
    out.message = "the room needs at least three vertical wall patches to define its outline";
    return out;
  }

  std::vector<bool> planned(patches.size(), true);
  std::vector<WallInfo> info(patches.size());
  for (size_t i = 0; i < patches.size(); ++i) {
    if (!isVerticalWall(patches[i])) {continue;}
    info[i] = b.wallInfo(i);
    if (!info[i].usable) {
      b.patch_message[i] = "wall is out of lift + arm reach at the stand distance";
      planned[i] = false;
    }
  }
  if (options.use_corner_stands) {b.cornerStands(info);}
  for (size_t i = 0; i < patches.size(); ++i) {
    if (isVerticalWall(patches[i]) && info[i].usable) {
      if (!b.planWallMiddle(i, info[i])) {
        planned[i] = false;
        b.patch_message[i] = "a column interval has no allowed stand that reaches it";
      }
    }
  }
  for (size_t i = 0; i < patches.size(); ++i) {
    if (patches[i].kind == SurfaceKind::kFloor || patches[i].kind == SurfaceKind::kCeiling) {
      if (!b.planHorizontal(i)) {planned[i] = false;}
    } else if (!isVerticalWall(patches[i])) {
      planned[i] = false;
      b.patch_message[i] = "patch is neither a vertical wall, a floor nor a ceiling";
    }
  }

  // A ceiling or floor stand that would sit closer than the minimum separation to a stand that can
  // also reach its tile is that stand: the tile joins its columns instead of a second base pose.
  auto mergeHorizontal = [&](std::vector<RoomStand> & horiz) {
      for (auto it = horiz.begin(); it != horiz.end();) {
        const StandColumns & c = it->columns.front();
        const SurfacePatch & p = patches[c.patch_index];
        const Vec2 corners[4] = {
          p.point(c.u_min, c.v_min).head<2>(), p.point(c.u_max, c.v_min).head<2>(),
          p.point(c.u_max, c.v_max).head<2>(), p.point(c.u_min, c.v_max).head<2>()};
        RoomStand * host = nullptr;
        for (auto * group : {&b.wall_stands, &horiz}) {
          for (auto & h : *group) {
            if (&h == &*it || (it->xy - h.xy).norm() >= options.min_stand_separation_m) {continue;}
            bool reaches = true;
            for (const auto & k : corners) {
              reaches = reaches && (k - h.xy).norm() <= b.horizontal_reach[c.patch_index];
            }
            if (reaches && !host) {host = &h;}
          }
        }
        if (host) {
          host->columns.push_back(std::move(it->columns.front()));
          it = horiz.erase(it);
        } else {
          ++it;
        }
      }
    };
  mergeHorizontal(b.floor_stands);
  mergeHorizontal(b.ceiling_stands);

  // Plan every column with the existing planner.
  auto planColumns = [&](std::vector<RoomStand> & stands) {
      for (auto & st : stands) {
        for (auto & c : st.columns) {
          c.coverage = planPatchCoverage(c.sub_patch, {}, tool, options.coverage);
          if (!c.coverage.success) {
            planned[c.patch_index] = false;
            b.patch_message[c.patch_index] = "planner failed: " + c.coverage.message;
          }
        }
      }
    };
  planColumns(b.wall_stands);
  planColumns(b.floor_stands);
  planColumns(b.ceiling_stands);

  // Order: walls, floor, ceiling; each group from the previous group's last stand.
  const Vec2 * from = options.use_start ? &options.start_xy : nullptr;
  Vec2 last = options.start_xy;
  double len = 0.0;
  for (auto * group : {&b.wall_stands, &b.floor_stands, &b.ceiling_stands}) {
    const auto ord = orderStands(*group, from);
    len += pathLength(*group, ord, from);
    for (const size_t k : ord) {out.stands.push_back(std::move((*group)[k]));}
    if (!ord.empty()) {
      last = out.stands.back().xy;
      from = &last;
    }
  }
  out.path_length_m = len;

  // Accounting against each patch's raster.
  const double swath = toolSwath(tool);
  double sum = 0.0;
  out.min_covered_percent = 100.0;
  bool all_ok = true;
  for (size_t i = 0; i < patches.size(); ++i) {
    const SurfacePatch & p = patches[i];
    SurfaceAccount acc;
    acc.patch_index = i;
    acc.patch_id = p.id;
    acc.kind = p.kind;
    acc.planned = planned[i];
    acc.message = b.patch_message[i];
    CoverageVerifier ver(p.u_min, p.u_max, p.v_min, p.v_max, options.coverage.resolution);
    std::vector<int> owners(static_cast<size_t>(ver.width()) * ver.height(), 0);
    const double res = options.coverage.resolution;
    for (const auto & st : out.stands) {
      bool serves = false;
      for (const auto & c : st.columns) {
        if (c.patch_index != i) {continue;}
        serves = true;
        // ownership: cells whose centre lies in the column rectangle
        for (int cv = 0; cv < ver.height(); ++cv) {
          const double v = std::min(p.v_min + (cv + 0.5) * res, p.v_max - 1e-6);
          if (v < c.v_min - kEps || v >= c.v_max - kEps) {continue;}
          for (int cu = 0; cu < ver.width(); ++cu) {
            const double u = std::min(p.u_min + (cu + 0.5) * res, p.u_max - 1e-6);
            if (u >= c.u_min - kEps && u < c.u_max - kEps) {++owners[static_cast<size_t>(cv) * ver.width() + cu];}
          }
        }
        const auto & fp = c.coverage.final_plan;
        const bool have_strips = std::any_of(fp.segments.begin(), fp.segments.end(),
            [](const MotionPlanSegment & s) {return s.mode == "cartesian";});
        for (const auto & seg : fp.segments) {
          if (have_strips && seg.mode != "cartesian") {continue;}
          ToolStroke stroke;
          stroke.swath_m = swath;
          for (uint32_t k = seg.start_index; k <= seg.end_index && k < fp.path.poses.size(); ++k) {
            const auto & ps = fp.path.poses[k].pose.position;
            const Eigen::Vector3d uvn = p.project(Eigen::Vector3d(ps.x, ps.y, ps.z));
            stroke.samples.push_back({uvn.x(), uvn.y(), true});
          }
          if (!stroke.samples.empty()) {ver.addStroke(stroke);}
        }
      }
      if (serves) {++acc.stands;}
    }
    for (const int o : owners) {
      if (o == 0) {++acc.unowned_cells;}
      if (o > 1) {++acc.multiply_owned_cells;}
    }
    const auto rep = ver.report();
    acc.target_cells = rep.target_cells;
    acc.covered_cells = rep.covered_cells;
    acc.covered_percent = acc.planned ? 100.0 * rep.covered_fraction : 0.0;
    acc.mean_overlap = rep.mean_overlap;
    all_ok = all_ok && acc.planned && acc.unowned_cells == 0 && acc.multiply_owned_cells == 0 &&
      acc.covered_percent >= options.required_coverage_percent;
    sum += acc.covered_percent;
    out.min_covered_percent = std::min(out.min_covered_percent, acc.covered_percent);
    out.accounts.push_back(std::move(acc));
  }
  out.mean_covered_percent = patches.empty() ? 0.0 : sum / static_cast<double>(patches.size());
  out.success = all_ok;
  if (!all_ok) {out.message = "at least one patch was not planned, is covered below the required percent, or has gaps or double ownership";}
  return out;
}

std::vector<std::string> checkRoomPlan(
  const RoomCoveragePlan & plan, const std::vector<SurfacePatch> & patches,
  const ToolCoverageProfile & tool, const RoomCoverageOptions & options)
{
  std::vector<std::string> problems;
  const Geometry g = makeGeometry(patches, options);
  const ReachModel reach(options.reach);
  const double standoff = toolStandoff(tool);
  for (size_t i = 0; i < plan.stands.size(); ++i) {
    const auto & st = plan.stands[i];
    std::ostringstream id;
    id << "stand " << i << " (" << st.xy.x() << ", " << st.xy.y() << ")";
    if (!g.allowed(st.xy)) {problems.push_back(id.str() + " is outside the room or inside wall clearance");}
    for (size_t j = i + 1; j < plan.stands.size(); ++j) {
      if ((plan.stands[j].xy - st.xy).norm() < options.min_stand_separation_m) {
        problems.push_back(id.str() + " is closer than the minimum separation to stand " + std::to_string(j));
      }
    }
    for (const auto & c : st.columns) {
      const SurfacePatch & p = patches[c.patch_index];
      if (!columnReachable(p, c, st.xy, reach, standoff)) {
        problems.push_back(id.str() + " does not reach a corner of its columns on patch " +
          std::to_string(p.id));
      }
    }
  }
  return problems;
}

}  // namespace coverage_planner
