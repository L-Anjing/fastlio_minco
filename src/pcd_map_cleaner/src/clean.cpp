#include "common.hpp"
#include <opencv2/imgproc.hpp>
#include <Eigen/Cholesky>
#include <random>
#include <queue>
#include <set>
namespace {
struct Cell {
  V sum = V::Zero();
  int n = 0, component = -1, foot = -1;
  double d = 0, tol = 0, floor = NAN;
  bool hole = false, confirmed = false;
  Label label = Structure;
  V point() const { return sum / n; }
};
struct Local {
  std::vector<double> samples;
  double tol;
};
// A column must have repeated circular cross-sections. Tall flat walls do not
// meet the angular coverage and radial support tests.
struct Cylinder {
  V pos;
  double radius, base, top;
  int score;
};
std::vector<Cylinder> poles(const Options &o, const Grid<Cell> &grid, const Pose &t,
                            Json::Value &r) {
  if (!o.cylinders)
    return {};
  auto range = o.cfg["cylinder_radius"].as<std::vector<double>>(std::vector<double>{.09, .22});
  require(range.size() == 2 && range[0] > 0 && range[1] > range[0], "invalid cylinder radius");
  double height = o.cfg["cylinder_height"].as<double>(.65), pitch = range[1] * 2;
  std::map<Key, Points> bins;
  std::map<Key, std::map<int, int>> floors;
  bool holes_only = o.cfg["cylinders_only_in_holes"].as<bool>(false);
  for (auto &[k, v] : grid) {
    if (v.label != Structure)
      continue;
    V p = v.point();
    auto b = key(p, pitch);
    for (int x = -1; x <= 1; ++x)
      for (int y = -1; y <= 1; ++y)
        ++floors[{b[0] + x, b[1] + y, 0}][int(lround(p.z() / .025))];
  }
  for (auto &[k, v] : grid) {
    if (v.label != Review || v.d < o.max_tol || (holes_only && !v.hole))
      continue;
    V p = v.point();
    auto b = key(p, pitch);
    for (int x = -1; x <= 1; ++x)
      for (int y = -1; y <= 1; ++y)
        bins[{b[0] + x, b[1] + y, 0}].push_back(p);
  }
  std::mt19937 rng(42);
  std::vector<Cylinder> hits;
  for (auto &[k, ps] : bins) {
    auto &hist = floors[k];
    if (hist.empty())
      continue;
    double floor_z = .025 * std::max_element(hist.begin(), hist.end(), [](auto &a, auto &b) {
                              return a.second < b.second;
                            })->first;
    ps.erase(
        std::remove_if(ps.begin(), ps.end(), [&](V p) { return p.z() < floor_z + .4 * height; }),
        ps.end());
    if (ps.size() < 65)
      continue;
    double bottom = 1e9, top = -1e9;
    for (auto &p : ps) {
      bottom = std::min(bottom, p.z());
      top = std::max(top, p.z());
    }
    if (top - floor_z < height || top - bottom < height * .45)
      continue;
    Cylinder best{};
    best.score = 0;
    for (int trial = 0; trial < 320; trial++) {
      auto sample = [&]() { return ps[rng() % ps.size()].head<2>().eval(); };
      Eigen::Vector2d a = sample(), b = sample() - a, c = sample() - a;
      double det = 2 * (b.x() * c.y() - b.y() * c.x());
      if (std::abs(det) < .005)
        continue;
      Eigen::Vector2d axis =
          a + Eigen::Vector2d(c.y() * b.squaredNorm() - b.y() * c.squaredNorm(),
                              b.x() * c.squaredNorm() - c.x() * b.squaredNorm()) /
                  det;
      double rad = (axis - a).norm();
      if (rad < range[0] || rad > range[1] ||
          (axis - center(k, pitch).head<2>()).cwiseAbs().maxCoeff() > pitch * .64)
        continue;
      unsigned angles = 0;
      std::map<int, unsigned> sectors;
      int count = 0, inner = 0;
      double h = -1e9;
      std::set<int> slices;
      for (auto &p : ps) {
        Eigen::Vector2d v = p.head<2>() - axis;
        double d = v.norm();
        if (d < rad - .032)
          ++inner;
        if (std::abs(d - rad) > .024)
          continue;
        unsigned angle = 1u << std::clamp(int(8 + atan2(v.y(), v.x()) * 8 / M_PI), 0, 15);
        sectors[int((p.z() - floor_z) / .15)] |= angle;
        angles |= angle;
        ++count;
        h = std::max(h, p.z());
        slices.insert(int(floor(p.z() / .1)));
      }
      int rings = 0;
      for (auto entry : sectors)
        rings += __builtin_popcount(entry.second) >= 10;
      if (rings >= 3 && h - floor_z >= height && slices.size() >= height * 6 &&
          __builtin_popcount(angles) >= 13 && count > 65 && inner < count * .22 &&
          count - inner > best.score)
        best = {V(axis.x(), axis.y(), 0), rad, floor_z, h, count - inner};
    }
    if (best.score)
      hits.push_back(best);
  }
  std::sort(hits.begin(), hits.end(), [](auto &a, auto &b) { return a.score > b.score; });
  std::vector<Cylinder> result;
  for (auto h : hits) {
    bool unique = true;
    for (auto &p : result)
      if ((h.pos - p.pos).norm() < h.radius + p.radius)
        unique = false;
    if (!unique)
      continue;
    // Estimate the actual floor from the low, horizontal mode around the shaft.
    std::map<int, int> levels;
    for (auto &[k, v] : grid) {
      V p = v.point();
      double d = (p - h.pos).head<2>().norm();
      if (d > h.radius + .04 && d < h.radius + .39 && p.z() < h.base + .08 && p.z() > h.base - .08)
        ++levels[lround(p.z() / .025)];
    }
    int n = 0;
    for (auto [z, num] : levels)
      if (num > n) {
        h.base = z * .025;
        n = num;
      }
    if (n < 8)
      continue;
    result.push_back(h);
    Json::Value rec;
    V p = t * V(h.pos.x(), h.pos.y(), h.base);
    for (int j = 0; j < 3; j++)
      rec["base_xyz"].append(p[j]);
    rec["radius"] = h.radius;
    rec["height"] = h.top - h.base;
    rec["score"] = h.score;
    r["cylinders"].append(rec);
  }
  return result;
}
// A downward extension belongs to one already identified component. Keep
// point-wise height tests separate from voxel connectivity (a voxel may contain
// both a rack foot and the actual support plane).
struct Foot {
  V origin, plane;
  double clearance;
  Label label;
  int removed = 0;
  double height(const V &p) const {
    return p.z() - origin.z() - plane.dot(V(p.x() - origin.x(), p.y() - origin.y(), 1));
  }
};

void traceFoot(const Options &o, const Surface &s, Grid<Cell> &grid,
               const std::vector<Key> &cluster, std::vector<Foot> &feet) {
  if (cluster.size() < 50)
    return;
  std::vector<double> levels;
  V low = V::Constant(1e9), high = -low;
  for (auto k : cluster) {
    const auto &v = grid.at(k);
    if (v.hole)
      return;
    if (std::isfinite(v.floor))
      levels.push_back(v.floor);
    low = low.cwiseMin(v.point());
    high = high.cwiseMax(v.point());
  }
  if (levels.size() < .85 * cluster.size())
    return;
  double level = median(levels);
  if (low.z() - level > o.far + .07 || low.z() - level < .06)
    return;
  // A nearby lip can change the coarse support vote along one side. Require
  // a dominant level, then exclude the lip itself with flatHeight per column.
  if (std::count_if(levels.begin(), levels.end(),
                    [&](double z) { return std::abs(z - level) > .025; }) > .30 * levels.size())
    return;

  // Project occupied columns, not the bounding rectangle or convex hull.
  double ring = .36, pad = o.cfg["foot_padding"].as<double>(.06);
  double minimum = o.cfg["foot_clearance"].as<double>(.025);
  require(minimum >= .015 && minimum <= .05 && pad >= 0 && pad <= .12,
          "invalid foot clearance or padding");
  Key start = key(low - V::Constant(ring + o.res), o.res),
      end = key(high + V::Constant(ring + o.res), o.res);
  auto pixel = [&](Key k) { return cv::Point(k[0] - start[0], k[1] - start[1]); };
  cv::Mat mask(end[1] - start[1] + 1, end[0] - start[0] + 1, CV_8U, cv::Scalar(255)), dist;
  for (auto k : cluster)
    mask.at<uint8_t>(pixel(k)) = 0;
  // Close short gaps inside a sparsely sampled frame without extending
  // its outer boundary. Erosion in the inverted mask acts on occupied cells.
  int span = std::min(int(std::ceil(.12 / o.res)), int(std::ceil(o.far / o.res)));
  cv::morphologyEx(
      mask, mask, cv::MORPH_OPEN,
      cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(2 * span + 1, 2 * span + 1)));
  cv::distanceTransform(mask, dist, cv::DIST_L2, cv::DIST_MASK_PRECISE);
  const auto bounds = cv::Rect(0, 0, mask.cols, mask.rows);
  V origin = .5 * (low + high);
  origin.z() = level;
  const double guard = .055 + o.res * .71;
  // Sample the outer ring, one observation per XY bin. Discard model edges,
  // nearby levels and previously identified objects before fitting.
  Points samples;
  for (int y = start[1]; y <= end[1]; ++y)
    for (int x = start[0]; x <= end[0]; ++x) {
      double d = dist.at<float>(pixel({x, y, 0})) * o.res;
      if (d < pad + .04 || d > ring)
        continue;
      V xy = center({x, y, 0}, o.res);
      double z = s.flatHeight(xy, level, guard);
      if (!std::isfinite(z))
        continue;
      const Cell *best = nullptr;
      for (int iz = int(floor((z - .065) / o.res)); iz <= int(floor((z + .065) / o.res)); ++iz) {
        auto it = grid.find({x, y, iz});
        if (it == grid.end() || it->second.hole || it->second.label != Structure)
          continue;
        if (!best || std::abs(it->second.point().z() - z) < std::abs(best->point().z() - z))
          best = &it->second;
      }
      if (best)
        samples.push_back(best->point() - origin);
    }
  if (samples.size() < 40)
    return;
  std::vector<double> heights;
  for (auto &p : samples)
    heights.push_back(p.z());
  V plane(0, 0, median(heights));
  double sigma = 0;
  for (int step = 0; step < 4; ++step) {
    M normal = M::Zero();
    V rhs = V::Zero();
    std::vector<double> residuals;
    for (auto &p : samples)
      residuals.push_back(std::abs(p.z() - plane.dot(V(p.x(), p.y(), 1))));
    sigma = 1.4826 * median(residuals);
    const double limit = std::clamp(3 * sigma, .012, .035);
    int inliers = 0;
    for (size_t j = 0; j < samples.size(); ++j) {
      if (residuals[j] > limit)
        continue;
      auto &p = samples[j];
      V v(p.x(), p.y(), 1);
      normal += v * v.transpose();
      rhs += v * p.z();
      ++inliers;
    }
    if (inliers < 32 || inliers < .7 * samples.size())
      return;
    // Require a broad, two-dimensional spread around the object. Reject
    // one-sided scans where height at the far feet would be extrapolated.
    auto solver = normal.ldlt();
    if (!solver.isPositive() || solver.vectorD().minCoeff() < .001 * inliers ||
        inliers * solver.solve(V::UnitZ()).z() > 3.)
      return;
    plane = solver.solve(rhs);
    if (!plane.allFinite() || plane.head<2>().norm() > .07 || std::abs(plane.z()) > .06)
      return;
  }
  double clearance = std::max(minimum, 3.5 * sigma);
  if (clearance > std::max(minimum, .035))
    return;
  int id = int(feet.size());
  feet.push_back({origin, plane, clearance, grid.at(cluster.front()).label});
  const auto &foot = feet.back();
  std::vector<Key> queue = cluster;
  for (auto k : cluster)
    grid.at(k).foot = id;
  // Descend only through observed voxels. Bridge one missing layer for sparse
  // returns, never cross a protected region, CAD height change or model hole.
  for (size_t i = 0; i < queue.size(); ++i) {
    const auto a = queue[i];
    for (int dx = -1; dx <= 1; dx++)
      for (int dy = -1; dy <= 1; dy++)
        for (int dz = -2; dz <= 0; dz++) {
          Key k{a[0] + dx, a[1] + dy, a[2] + dz};
          auto it = grid.find(k);
          if (it == grid.end())
            continue;
          auto &v = it->second;
          if (v.foot >= 0 || v.hole || v.component >= 0)
            continue;
          auto q = pixel(k);
          if (!bounds.contains(q) || dist.at<float>(q) * o.res > pad + 1e-6)
            continue;
          V p = v.point();
          if (p.z() > level + o.far + o.res || foot.height(p) < clearance - o.res)
            continue;
          if (!std::isfinite(s.flatHeight(center(k, o.res), level, guard)))
            continue;
          v.foot = id;
          // A mixed voxel may contain points above threshold, but platform
          // points must not propagate the search laterally along the floor.
          if (foot.height(p) >= clearance)
            queue.push_back(k);
        }
  }
}

} // namespace
std::vector<Label> clean(const Options &o, const Cloud &c, const Pose &t, const Surface &s,
                         Json::Value &r) {
  const Pose inv = t.inverse();
  Grid<Cell> grid;
  std::vector<Label> labels(c.pts.size(), Protected);
  std::vector<Cell *> refs(c.pts.size());
  for (size_t i = 0; i < c.pts.size(); i++) {
    V p = inv * c.pts[i];
    int region = s.region(p);
    if (!region)
      continue;
    Cell &cell = grid[key(p, o.res)];
    cell.sum += p;
    cell.n++;
    cell.hole |= region == 2;
    refs[i] = &cell;
  }
  require(!grid.empty(), "no points in aligned field");
  Grid<Local> stats;
  for (auto &[k, v] : grid) {
    v.d = s.distance(v.point());
    if (v.d < o.max_tol)
      stats[key(v.point(), o.local)].samples.push_back(v.d);
  }
  for (auto &[k, local] : stats) {
    double m = median(local.samples);
    for (auto &v : local.samples)
      v = std::abs(v - m);
    local.tol = local.samples.size() < 12
                    ? o.max_tol
                    : std::clamp(m + 4.4478 * median(local.samples) + .01, o.min_tol, o.max_tol);
  }
  Grid<Vote> votes;
  for (auto &[k, v] : grid) {
    auto it = stats.find(key(v.point(), o.local));
    v.tol = it == stats.end() ? o.max_tol : it->second.tol;
    if (v.d <= v.tol)
      continue;
    v.label = Review;
    v.floor = s.support(v.point());
  }
  // Missing CAD coverage is not free space. Extend only an observed, locally
  // dominant floor across small gaps to disconnect separate objects in the gap.
  std::map<Key, std::map<int, int>> ground;
  for (auto &[k, v] : grid) {
    if (v.label != Structure)
      continue;
    V p = v.point();
    auto a = key(p, o.local);
    ++ground[{a[0], a[1], 0}][int(lround(p.z() / .025))];
  }
  std::map<Key, double> estimates;
  for (auto &[k, v] : grid) {
    if (!v.hole || v.label != Review)
      continue;
    auto a = key(v.point(), o.local);
    a[2] = 0;
    if (!estimates.count(a)) {
      std::map<int, int> hist;
      for (int x = -1; x <= 1; x++)
        for (int y = -1; y <= 1; y++)
          for (auto [z, n] : ground[{a[0] + x, a[1] + y, 0}])
            hist[z] += n;
      int n = 0;
      estimates[a] = NAN;
      for (auto [z, count] : hist)
        if (count > n && count >= 30) {
          estimates[a] = z * .025;
          n = count;
        }
    }
    double z = estimates[a];
    if (!std::isfinite(z))
      continue;
    v.floor = z;
    if (std::abs(v.point().z() - z) < o.max_tol)
      v.label = Structure;
  }
  auto cylinders = poles(o, grid, t, r);
  if (!o.bag.empty())
    for (size_t i = 0; i < refs.size(); ++i)
      if (refs[i] && refs[i]->label == Review)
        votes.try_emplace(key(c.pts[i], o.res));
  vote_bag(o, c, votes, r["temporal"]);
  auto dynamic = [&](const V &p) {
    auto it = votes.find(key(p, o.res));
    if (it == votes.end())
      return false;
    auto v = it->second;
    return v.free >= 5 && v.free >= 2 * v.occupied && v.occupied > 0;
  };
  std::vector<Foot> feet;
  const bool trace = o.cfg["trace_feet"].as<bool>(true);
  int components = 0;
  for (auto &[k, seed] : grid) {
    if (seed.label != Review || seed.component != -1 || seed.d + 1e-8 < o.far)
      continue;
    std::vector<Key> queue{k};
    seed.component = components;
    V lo = seed.point(), hi = lo;
    int support = 0, moving = 0, hole = 0, points = 0;
    bool touches = false;
    double min_h = 1e9, max_h = -1e9;
    for (size_t i = 0; i < queue.size(); ++i) {
      auto a = queue[i];
      auto &v = grid.at(a);
      V p = v.point();
      points += v.n;
      hole += v.hole;
      for (int axis = 0; axis < 2 && !touches; axis++)
        touches = !s.region(p + .055 * V::Unit(axis)) || !s.region(p - .055 * V::Unit(axis));
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
      if (std::isfinite(v.floor) && p.z() > v.floor + .10) {
        ++support;
        min_h = std::min(min_h, p.z() - v.floor);
        max_h = std::max(max_h, p.z() - v.floor);
      }
      moving += dynamic(t * p);
      for (int dx = -1; dx <= 1; dx++)
        for (int dy = -1; dy <= 1; dy++)
          for (int dz = -1; dz <= 1; dz++) {
            Key b{a[0] + dx, a[1] + dy, a[2] + dz};
            auto it = grid.find(b);
            if (it == grid.end() || it->second.label != Review || it->second.d + 1e-8 < o.far ||
                it->second.component != -1)
              continue;
            it->second.component = components;
            queue.push_back(b);
          }
    }
    ++components;
    V size = hi - lo + V::Constant(o.res);
    double width = size.head<2>().minCoeff(), length = size.head<2>().maxCoeff();
    double n = queue.size();
    // Require an upright, compact, supported volume, not an isolated plane or a long strip.
    bool compact = !touches && width > .18 && length < 1.55 && size.z() > .24 && size.z() < 2.25 &&
                   n > 70 && support > .75 * n && min_h < .30 && max_h < 2.35 && hole < .12 * n &&
                   n * std::pow(o.res, 3) / size.prod() > .015;
    bool temporal =
        moving >= 5 && moving > .28 * n && length < 3.5 && size.z() < 2.5 && support > .6 * n;
    if (n >= 60) {
      Json::Value rec;
      for (int j = 0; j < 3; j++) {
        rec["min_prior"].append(lo[j]);
        rec["max_prior"].append(hi[j]);
      }
      rec["boundary_contact"] = touches;
      rec["points"] = points;
      rec["voxels"] = int(n);
      rec["moving"] = moving;
      rec["support"] = support;
      rec["holes"] = hole;
      rec["compact"] = compact;
      r["clusters"].append(rec);
    }
    for (auto &a : queue) {
      auto &cell = grid.at(a);
      if (temporal)
        cell.label = Moving;
      else if (compact && o.cfg["remove_compact"].as<bool>(true))
        cell.label = Extra;
      cell.confirmed = cell.label >= Extra;
    }
    if (trace && !touches && !hole && grid.at(k).confirmed)
      traceFoot(o, s, grid, queue, feet);
  }
  // One constrained growth pass includes surfaces just inside the seed threshold.
  int radius = std::min(5, int(ceil((o.far - o.min_tol) / o.res)));
  for (auto &[k, v] : grid) {
    if (v.label != Review || v.hole || v.d >= o.far - 1e-8 || v.d < .07)
      continue;
    int closest = radius * radius + 1;
    for (int x = -radius; x <= radius; ++x)
      for (int y = -radius; y <= radius; ++y)
        for (int z = -radius; z <= radius; ++z) {
          int ds = x * x + y * y + z * z;
          if (ds >= closest)
            continue;
          auto it = grid.find({k[0] + x, k[1] + y, k[2] + z});
          if (it != grid.end() && it->second.confirmed) {
            closest = ds;
            v.label = it->second.label;
          }
        }
  }
  for (size_t i = 0; i < refs.size(); ++i) {
    if (!refs[i])
      continue;
    auto &v = *refs[i];
    V p = inv * c.pts[i];
    Label l = v.label;
    if (l == Review && v.component < 0 && !v.hole && std::isfinite(v.floor) &&
        p.z() > v.floor + .1 && dynamic(c.pts[i]) && v.d >= o.max_tol)
      l = Moving;
    for (auto &h : cylinders) {
      double radial = std::abs((p - h.pos).head<2>().norm() - h.radius);
      if (radial < .048 && p.z() > h.base + .036 && p.z() < h.top + .08)
        l = Pole;
    }
    if (l >= Extra) {
      double tol = l == Pole ? o.min_tol : v.tol;
      if (s.distance(p) <= tol ||
          (v.hole && l != Pole && (!std::isfinite(v.floor) || p.z() < v.floor + tol)))
        l = Structure;
    }
    if (l < Extra && v.foot >= 0 && !v.hole && v.component < 0) {
      auto &f = feet[v.foot];
      double h = f.height(p);
      if (h > f.clearance && h <= o.far + o.res && s.region(p) == 1) {
        l = f.label;
        ++f.removed;
      }
    }
    labels[i] = l;
  }
  r["foot_extension"]["enabled"] = trace;
  int added = 0;
  for (const auto &f : feet) {
    Json::Value record;
    record["clearance_m"] = f.clearance;
    record["additional_removed"] = f.removed;
    for (int j = 0; j < 3; ++j) {
      record["origin_prior_m"].append(f.origin[j]);
      record["local_plane"].append(f.plane[j]);
    }
    r["foot_extension"]["fits"].append(record);
    added += f.removed;
  }
  r["foot_extension"]["additional_removed"] = added;
  r["candidates_voxels"] = int(votes.size());
  r["components"] = components;
  const char *names[] = {
      "outside_or_protected", "structure", "review", "compact", "pole", "moving"};
  for (int i = 0; i < 6; i++)
    r["classes"][names[i]] = int(std::count(labels.begin(), labels.end(), Label(i)));
  return labels;
}
