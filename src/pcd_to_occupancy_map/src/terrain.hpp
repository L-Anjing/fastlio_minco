#pragma once
#include <cstdint>
#include <vector>
#include <opencv2/core.hpp>
#include <pcd_to_occupancy_map/msg/topology.hpp>

namespace terrain
{
using Point = cv::Point2d;
using Topology = pcd_to_occupancy_map::msg::Topology;
struct Config
{
  std::vector<double> heights{0., .6, .9};
  double tolerance = .08, cliff = .10;
  double slope_min = 5., slope_max = 35., radius = .2, residual = .02;
  double rise = .15, tread = .30, rise_error = .025;
  double half_width = .5, min_width = .65, min_area = .5;
  double z_min = .15, z_max = 1.5;
  int min_points = 2;
  // x0,y0,x1,y1,width,type,mode,lower level,upper level (low to high).
  std::vector<double> overrides;
};

struct Grid
{
  Grid(int w, int h, double res, Point origin);
  int index(Point p) const;
  Point center(int i) const;
  void build(
    const Config & cfg, std::vector<std::vector<float>> & samples,
    double min_z, double max_z);
  int width, height;
  double resolution;
  Point origin;
  std::vector<float> surface;
  std::vector<int8_t> occupancy, type, direction, level, fences;
  Topology topology;
};
}  // namespace terrain
