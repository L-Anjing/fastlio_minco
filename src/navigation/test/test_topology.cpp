#include "topology.hpp"
#include <gtest/gtest.h>

namespace navigation::terrain_core
{
TEST(Topology, SegmentStopsAtGridCorner)
{
  GridGeometry geo(4, 4, 1., {0., 0.});
  // The goal lies on a corner. Only x changes cell, y is already in row 2.
  const auto steps = trace_grid_crossings(geo, {1.5, 2.5}, {2., 2.});
  ASSERT_EQ(steps.size(), 1u);
  EXPECT_EQ(steps.back().to, Eigen::Vector2i(2, 2));
}

TEST(Topology, DirectedObliqueGateAndBlockedLane)
{
  auto g = std::make_shared<TopologyRules::Graph>();
  g->info.width = g->info.height = 100;
  g->info.resolution = .05;
  g->info.origin.orientation.w = 1.;
  g->region_level = {-1, 0, 1};
  g->level_heights = {0., .6, .9};
  g->region.resize(10000);
  g->passage.resize(10000);
  auto & p = g->passages.emplace_back();
  p.lower_region = 1; p.upper_region = 2;
  p.type = 2; p.allow_up = true;
  p.lower_x = 1.; p.lower_y = 1.;
  p.upper_x = 4.; p.upper_y = 2.;
  p.width = 1.;
  GridGeometry geo(g->info);
  Eigen::Vector2d u = Eigen::Vector2d(3, 1).normalized();
  Eigen::Vector2d v(-u.y(), u.x());
  std::vector<uint8_t> costs(10000);
  for (int i = 0; i < 10000; ++i) {
    Eigen::Vector2d d = geo.cell_center({i % 100, i / 100}) - Eigen::Vector2d(1, 1);
    if (d.dot(u) < 0.) {g->region[i] = 1;} else if (d.dot(u) > std::sqrt(10.)) {
      g->region[i] = 2;
    } else if (std::abs(d.dot(v)) < .5) {g->passage[i] = 1;} else {g->region[i] = 1;}
  }
  TopologyRules rules(g, geo);
  Eigen::Vector2i a(10, 18), b(90, 45);
  CostMap cost(geo, costs);
  EXPECT_TRUE(rules.reachable(a, b));
  EXPECT_FALSE(rules.reachable(b, a));
  EXPECT_FALSE(rules.connections(cost, a, b, 253, .966).empty());
  EXPECT_FALSE(rules.segment(cost, {4.3, 2.1}, {.7, .9}, 253, .966));
  EXPECT_FALSE(rules.segment(cost, {2.5, 2.5}, {2.5, 1.5}, 253, .966));
  EXPECT_FALSE(rules.segment(cost, {1., 4.}, {4.8, 4.}, 253, .966));
  for (size_t i = 0; i < costs.size(); ++i) {
    if (g->passage[i] && i % 100 == 50) {costs[i] = 254;}
  }
  EXPECT_TRUE(rules.connections(CostMap(geo, costs), a, b, 253, .966).empty());
  g->region.pop_back();
  EXPECT_THROW(TopologyRules(g, geo), std::invalid_argument);
}
}  // namespace navigation::terrain_core
