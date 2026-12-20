#pragma once
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>
#include <json/json.h>
#include <array>
#include <filesystem>
#include <iostream>
#include <fstream>
#include <unordered_map>
#include <algorithm>
#include <numeric>
#include <memory>
#include <cmath>

namespace fs = std::filesystem;
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using Pose = Eigen::Isometry3d;
using Points = std::vector<V>;
using Key = std::array<int, 3>;
struct Hash {
  size_t operator()(Key k) const { return k[0] * 73856093u ^ k[1] * 19349663u ^ k[2] * 83492791u; }
};
template <class T> using Grid = std::unordered_map<Key, T, Hash>;
inline Key key(const V &v, double res) {
  return {int(floor(v.x() / res)), int(floor(v.y() / res)), int(floor(v.z() / res))};
}
inline V center(Key k, double res) { return V(k[0] + .5, k[1] + .5, k[2] + .5) * res; }
inline double median(std::vector<double> a) {
  if (a.empty())
    return 0;
  auto it = a.begin() + a.size() / 2;
  std::nth_element(a.begin(), it, a.end());
  return *it;
}
inline void require(bool condition, std::string message) {
  if (!condition)
    throw std::runtime_error(message);
}
inline V vec(const YAML::Node &a) {
  require(a.size() == 3, "expected XYZ triple");
  return {a[0].as<double>(), a[1].as<double>(), a[2].as<double>()};
}
struct Options {
  YAML::Node cfg;
  fs::path prior, input, mesh, bag, out;
  double scale, leaf, res, margin, min_tol, max_tol, far, local;
  bool cylinders;
};
struct Cloud {
  Points pts;
  std::vector<float> intensity;
  std::vector<uint8_t> raw;
  size_t stride = 0;
  std::string header;
};
enum Label : uint8_t { Protected, Structure, Review, Extra, Pole, Moving };
Cloud read_cloud(fs::path path, bool raw);
void save_cloud(const Options &, const Cloud &, const std::vector<Label> &, Json::Value &);
void write_prior(fs::path, const Points &, const Pose &);
struct Tree {
  struct Impl;
  std::shared_ptr<Impl> impl;
  explicit Tree(const Points &);
  int nearest(const V &, double &distance) const;
  V normal(const V &, int count = 14) const;
};
Pose register_maps(const Options &, const Points &, const Points &, Json::Value &);
struct Surface {
  struct Impl;
  std::shared_ptr<Impl> impl;
  Surface(const Options &, const Points &, Json::Value &);
  // 0 outside/protected, 1 covered, 2 internal hole
  int region(const V &) const;
  double distance(const V &) const;
  double support(const V &) const;
  double flatHeight(const V &xy, double level, double radius) const;
  void save(YAML::Emitter &) const;
};
struct Vote {
  int occupied = 0, free = 0, last_occ = -1, last_free = -1;
};
void vote_bag(const Options &, const Cloud &, Grid<Vote> &, Json::Value &);
std::vector<Label> clean(const Options &, const Cloud &, const Pose &, const Surface &,
                         Json::Value &);
