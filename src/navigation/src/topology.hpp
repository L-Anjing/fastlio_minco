#pragma once
#include <pcd_to_occupancy_map/msg/topology.hpp>
#include <navigation/terrain_core/path_planner/search/grid_utils.hpp>

namespace navigation::terrain_core
{
// Region and passage ids sampled at the current costmap cell centres. The
// original graph is immutable for the lifetime of one planning snapshot.
struct TopologyRules
{
  using Cell = Eigen::Vector2i;
  using Point = Eigen::Vector2d;
  using Graph = pcd_to_occupancy_map::msg::Topology;
  Graph::ConstSharedPtr graph;
  GridGeometry geometry;
  std::vector<uint32_t> region, passage;

  TopologyRules(Graph::ConstSharedPtr msg, const GridGeometry & geo);
  size_t index(const Cell & c) const {return c.y() * geometry.width() + c.x();}
  bool reachable(const Cell & start, const Cell & goal) const;
  bool permits(const Cell & from, const Cell & to, const Point & motion, double cosine) const;
  bool segment(
    const CostMap & cost, const Point & a, const Point & b, int limit,
    double cosine) const;
  struct Connection
  {
    Cell from, to;
    double penalty;
  };
  std::vector<Connection> connections(
    const CostMap & cost,
    const Cell & start, const Cell & goal, int limit, double cosine) const;
};
}  // namespace navigation::terrain_core
