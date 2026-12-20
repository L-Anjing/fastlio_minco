#include "topology.hpp"

#include <cmath>
#include <stdexcept>

namespace navigation::terrain_core
{
TopologyRules::TopologyRules(Graph::ConstSharedPtr msg, const GridGeometry & geo)
: graph(std::move(msg)), geometry(geo), region(geo.width() * geo.height()), passage(region.size())
{
  const auto & g = *graph;
  const auto n = size_t(g.info.width) * g.info.height;
  if (n == 0 || g.region.size() != n || g.passage.size() != n ||
    g.region_level.empty() || g.level_heights.size() != 3 ||
    std::abs(g.info.resolution - geo.resolution()) > 1e-6)
  {
    throw std::invalid_argument("invalid topology dimensions or resolution");
  }
  for (const auto & b:g.passages) {
    if (!b.lower_region || !b.upper_region || b.lower_region >= g.region_level.size() ||
      b.upper_region >= g.region_level.size() || g.region_level[b.lower_region] < 0 ||
      g.region_level[b.upper_region] > 2 ||
      g.region_level[b.lower_region] + 1 != g.region_level[b.upper_region] ||
      (b.type != 2 && b.type != 3) || !(b.width > 0 && b.width < 100) ||
      !std::isfinite(b.lower_x + b.upper_x + b.lower_y + b.upper_y) ||
      std::hypot(b.lower_x - b.upper_x, b.lower_y - b.upper_y) < geo.resolution())
    {
      throw std::invalid_argument("invalid terrain passage");
    }
  }
  GridGeometry source(g.info);
  for (int y = 0; y < geo.height(); ++y) {
    for (int x = 0; x < geo.width(); ++x) {
      Cell c(x, y);
      auto s = source.containing_cell(geo.cell_center(c));
      if (!s) {continue;}
      size_t i = index(c), j = s->y() * g.info.width + s->x();
      region[i] = g.region[j];
      passage[i] = g.passage[j];
      if (region[i] >= g.region_level.size() || passage[i] > g.passages.size() ||
        (region[i] && passage[i])) {throw std::invalid_argument("invalid topology cell");}
    }
  }
}

bool TopologyRules::reachable(const Cell & start, const Cell & goal) const
{
  std::vector<bool> seen(graph->region_level.size(), false);
  auto a = index(start), b = index(goal);
  if (passage[a] && passage[a] == passage[b]) {return true;}
  if (auto id = passage[a]) {
    const auto & p = graph->passages[id - 1];
    seen[p.upper_region] = p.allow_up;
    seen[p.lower_region] = p.allow_down;
  } else if (region[a]) {seen[region[a]] = true;}
  bool change = true;
  while (change) {
    change = false;
    for (const auto & p:graph->passages) {
      if (p.allow_up && seen[p.lower_region] && !seen[p.upper_region]) {
        seen[p.upper_region] = true;
        change = true;
      }
      if (p.allow_down && seen[p.upper_region] && !seen[p.lower_region]) {
        seen[p.lower_region] = true;
        change = true;
      }
    }
  }
  if (auto id = passage[b]) {
    const auto & p = graph->passages[id - 1];
    return (p.allow_up && seen[p.lower_region]) || (p.allow_down && seen[p.upper_region]);
  }
  return seen[region[b]];
}

bool TopologyRules::permits(
  const Cell & from, const Cell & to, const Point & motion,
  double cosine) const
{
  auto i = index(from), j = index(to);
  if (!passage[i] && !passage[j]) {return region[i] && region[i] == region[j];}
  if (passage[i] && passage[j] && passage[i] != passage[j]) {return false;}
  const auto & b = graph->passages[std::max(passage[i], passage[j]) - 1];
  Point lo(b.lower_x, b.lower_y), hi(b.upper_x, b.upper_y);
  Point axis = (hi - lo).normalized();
  double along = motion.dot(axis);
  if (std::abs(along) < cosine * motion.norm() || !(along > 0 ? b.allow_up : b.allow_down)) {
    return false;
  }
  if (passage[i] && passage[j]) {return true;}
  // A flat cell must be immediately beyond the correct end, never on a side.
  bool low = (along > 0) == !passage[i];
  auto flat = passage[i] ? to : from;
  Point offset = geometry.cell_center(flat) - (low ? lo : hi);
  double axial = offset.dot(axis) * (low ? -1 : 1);
  return region[index(flat)] == (low ? b.lower_region : b.upper_region) &&
         axial >= -1e-6 && axial <= 1.5 * geometry.resolution() &&
         std::abs(offset.dot(Point(-axis.y(), axis.x()))) <= b.width * .5;
}

bool TopologyRules::segment(
  const CostMap & cost, const Point & a, const Point & b,
  int limit, double cosine) const
{
  auto start = geometry.containing_cell(a), goal = geometry.containing_cell(b);
  if (!start || !goal || !grid_cell_traversable(cost, *start, limit)) {return false;}
  Point motion = b - a;
  if (motion.squaredNorm() < 1e-18) {return true;}
  Cell c = *start;
  for (const auto & step:trace_grid_crossings(geometry, a, b)) {
    if (!grid_cell_traversable(cost, step.to, limit) ||
      !grid_edge_avoids_corner_cutting(cost, c, step.to, limit) ||
      !permits(c, step.to, motion, cosine)) {return false;}
    c = step.to;
  }
  return c == *goal && permits(c, c, motion, cosine);
}

// Generate one straight A* edge per clear lane. Test the continuous travel
// direction, not the staircase of 8-connected cells along an oblique ramp.
std::vector<TopologyRules::Connection> TopologyRules::connections(
  const CostMap & cost, const Cell & start, const Cell & goal, int limit, double cosine) const
{
  std::vector<Connection> edges;
  double r = geometry.resolution();
  for (size_t id = 1; id <= graph->passages.size(); ++id) {
    const auto & p = graph->passages[id - 1];
    Point low(p.lower_x, p.lower_y), high(p.upper_x, p.upper_y);
    Point u = (high - low).normalized(), v(-u.y(), u.x());
    auto add = [&](Cell a, Cell b, double penalty = 0.) {
        if (a != b &&
          segment(cost, geometry.cell_center(a), geometry.cell_center(b), limit, cosine))
        {
          // A short approach needs room to align with the passage axis.
          const Point axis = (b - a).cast<double>().normalized();
          for (const Cell & v : {Cell(a - start), Cell(goal - b)}) {
            if (v.norm() * r < .30) {
              penalty += r * std::abs(v.x() * axis.y() - v.y() * axis.x());
            }
          }
          edges.push_back({a, b, penalty});
        }
      };
    for (int k = 0; k * r <= p.width; ++k) {
      Point shift = v * ((k % 2 ? -1 : 1) * ((k + 1) / 2) * r);
      auto a = geometry.containing_cell(low - u * r + shift);
      auto b = geometry.containing_cell(high + u * r + shift);
      if (!a || !b || region[index(*a)] != p.lower_region || region[index(*b)] != p.upper_region) {
        continue;
      }
      // Leave room for turns at both ends of ramps and one-way stairs.
      // Bidirectional stairs allow a short landing to line up directly.
      const bool center = p.type == static_cast<uint8_t>(TerrainType::SLOPE) ||
        p.allow_up != p.allow_down;
      const double centering_cost = center ? 3. * shift.norm() : 0.;
      if (p.allow_up) {add(*a, *b, centering_cost);}
      if (p.allow_down) {add(*b, *a, centering_cost);}
      if (passage[index(start)] == id) {add(start, *a); add(start, *b);}
      if (passage[index(goal)] == id) {add(*a, goal); add(*b, goal);}
    }
    if (passage[index(start)] == id && passage[index(goal)] == id) {add(start, goal);}
  }
  return edges;
}
}  // namespace navigation::terrain_core
