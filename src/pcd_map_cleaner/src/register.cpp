#include "common.hpp"
#include <opencv2/imgproc.hpp>
#include <Eigen/Eigenvalues>
#include <Eigen/Cholesky>

namespace {
Points thin(const Points &p, double leaf) {
  Grid<int> cells;
  Points q;
  for (auto &v : p)
    if (cells.emplace(key(v, leaf), 1).second)
      q.push_back(v);
  return q;
}
// Fit the most populated horizontal level; keep the Z-up convention.
Pose level(const Points &pts) {
  std::map<int, int> levels;
  for (auto &p : pts)
    ++levels[lround(p.z() / .06)];
  double z = std::max_element(levels.begin(), levels.end(),
                              [](auto a, auto b) { return a.second < b.second; })
                 ->first *
             .06;
  Pose t = Pose::Identity();
  t.translation().z() = -z;
  for (int i = 0; i < 3; ++i) {
    M h = M::Zero();
    V g = V::Zero();
    for (auto &v : pts) {
      V p = t * v;
      if (std::abs(p.z()) > .065)
        continue;
      V a(p.x(), p.y(), 1);
      h += a * a.transpose();
      g += a * p.z();
    }
    V fit = h.ldlt().solve(g);
    if (!fit.allFinite() || fit.head<2>().norm() > .18)
      break;
    t.pretranslate(V(0, 0, -fit.z()));
    t.prerotate(Eigen::Quaterniond::FromTwoVectors(V(-fit.x(), -fit.y(), 1), V::UnitZ()));
  }
  return t;
}
struct Image {
  cv::Mat mat;
  V origin;
};
// Binary height slices. Multiple returns in an XY column emphasize vertical edges.
Image raster(const Points &pts, Pose t, double step, int border) {
  V low = V::Constant(1e10), high = -low;
  for (auto &p : pts) {
    V q = t * p;
    low = low.cwiseMin(q);
    high = high.cwiseMax(q);
  }
  V span = (high - low) / step;
  require(span.head<2>().maxCoeff() + 2 * border < 3500, "check map units or extent");
  cv::Mat a =
      cv::Mat::zeros(int(span.y()) + 1 + 2 * border, int(span.x()) + 1 + 2 * border, CV_32FC4);
  low.head<2>().array() -= border * step;
  low.z() = 0;
  for (auto &p : pts) {
    V q = t * p - low;
    if (q.z() < -.12 || q.z() > 3.5)
      continue;
    auto &v = a.at<cv::Vec4f>(int(q.y() / step), int(q.x() / step));
    int band = q.z() < .09 ? 0 : q.z() < .46 ? 1 : q.z() < .76 ? 2 : 3;
    v[band] = band == 0 ? .5f : 1.f;
  }
  cv::GaussianBlur(a, a, {5, 5}, 1);
  return {a, low};
}
std::vector<Pose> starts(const Options &o, const Points &prior, const Points &scan) {
  auto cfg = o.cfg;
  if (cfg["initial_pose"]) {
    auto a = cfg["initial_pose"].as<std::vector<double>>();
    require(a.size() == 6, "initial_pose requires xyz roll pitch yaw (deg)");
    Pose t = Pose::Identity();
    t.translation() = V(a[0], a[1], a[2]);
    for (int i = 2; i >= 0; --i)
      t.rotate(Eigen::AngleAxisd(a[i + 3] * M_PI / 180, V::Unit(i)));
    return {t};
  }
  if (cfg["pairs"]) {
    auto pairs = cfg["pairs"];
    require(pairs.size() >= 3, "need >=3 point pairs");
    Eigen::Matrix3Xd a(3, pairs.size()), b(3, pairs.size());
    for (size_t i = 0; i < pairs.size(); ++i) {
      a.col(i) = vec(pairs[i][0]);
      b.col(i) = vec(pairs[i][1]);
    }
    for (auto *m : {&a, &b}) {
      Eigen::Matrix3Xd centered = m->colwise() - m->rowwise().mean();
      require(centered.fullPivLu().rank() >= 2, "collinear pairs");
    }
    return {Pose(Eigen::umeyama(a, b, false))};
  }
  auto a = level(prior), b = level(scan);
  double step = std::max(.08, o.leaf * 2);
  int border = 0;
  for (auto &v : prior)
    border = std::max(border, int((v - prior[0]).norm() / step) + 3);
  Image target = raster(scan, b, step, border);
  std::vector<std::pair<double, Pose>> scores;
  for (int deg = 0; deg < 360; deg += 5) {
    Pose t = Eigen::AngleAxisd(deg * M_PI / 180, V::UnitZ()) * a;
    Image pattern = raster(prior, t, step, 0);
    cv::Mat result;
    cv::matchTemplate(target.mat, pattern.mat, result, cv::TM_CCORR_NORMED);
    for (int j = 0; j < 2; j++) {
      double score;
      cv::Point loc;
      cv::minMaxLoc(result, nullptr, &score, nullptr, &loc);
      Pose pose = t;
      pose.pretranslate(target.origin - pattern.origin + step * V(loc.x, loc.y, 0));
      scores.emplace_back(score, b.inverse() * pose);
      cv::circle(result, loc, 12, cv::Scalar(0), -1);
    }
  }
  std::sort(scores.begin(), scores.end(), [](auto &a, auto &b) { return a.first > b.first; });
  std::vector<Pose> seeds;
  for (auto &s : scores) {
    seeds.push_back(s.second);
    if (seeds.size() == 10)
      break;
  }
  return seeds;
}
struct Match {
  Pose t;
  double score = 0, rmse = 0, overlap = 0, wall = 0;
};
Match refine(Pose t, const Points &p, const Points &normals, const Points &scan, const Tree &tree) {
  for (double gate : {.32, .16, .085}) {
    int stride = gate > .2 ? 7 : gate > .1 ? 4 : 2;
    for (int k = 0; k < 15; ++k) {
      Eigen::Matrix<double, 6, 6> h = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
      for (size_t i = 0; i < p.size(); i += stride) {
        V q = t * p[i], n = t.linear() * normals[i];
        double d;
        int j = tree.nearest(q, d);
        if (d > gate)
          continue;
        double r = n.dot(q - scan[j]);
        double weight = std::pow(1 - std::pow(r / gate, 2), 2);
        Eigen::Matrix<double, 6, 1> jac;
        jac << q.cross(n), n;
        h.noalias() += weight * jac * jac.transpose();
        g += weight * r * jac;
      }
      h.diagonal().array() += 1e-6;
      Eigen::Matrix<double, 6, 1> x = h.ldlt().solve(-g);
      if (!x.allFinite() || x.norm() < 1e-5)
        break;
      double angle = x.head<3>().norm();
      if (angle > 1e-10)
        t.prerotate(Eigen::AngleAxisd(angle, x.head<3>() / angle));
      t.pretranslate(x.tail<3>());
    }
  }
  Match m{t};
  double all = 0, hit = 0, wall = 0, whit = 0, sse = 0;
  for (size_t i = 0; i < p.size(); ++i) {
    V q = t * p[i], n = t.linear() * normals[i];
    double d;
    int j = tree.nearest(q, d);
    bool vertical = std::abs(n.z()) < .45;
    ++all;
    wall += vertical;
    if (d < .095) {
      ++hit;
      whit += vertical;
      sse += std::pow(n.dot(q - scan[j]), 2);
    }
  }
  m.overlap = hit / all;
  m.wall = whit / std::max(1., wall);
  m.rmse = sqrt(sse / std::max(1., hit));
  m.score = .6 * m.overlap + .4 * m.wall - m.rmse;
  return m;
}
} // namespace
Pose register_maps(const Options &o, const Points &prior, const Points &raw, Json::Value &r) {
  auto p = thin(prior, o.leaf), s = thin(raw, o.leaf);
  require(p.size() > 30 && s.size() > 30, "insufficient occupied voxels");
  Tree pt(p), st(s);
  Points normals;
  for (auto &v : p)
    normals.push_back(pt.normal(v));
  std::vector<Match> results;
  for (auto &t : starts(o, p, s))
    results.push_back(refine(t, p, normals, s, st));
  std::sort(results.begin(), results.end(), [](auto &a, auto &b) { return a.score > b.score; });
  auto best = results.front();
  double gap = 1;
  for (auto &m : results) {
    auto delta = m.t * best.t.inverse();
    if (delta.translation().norm() > .25 || Eigen::AngleAxisd(delta.linear()).angle() > .08) {
      gap = best.score - m.score;
      break;
    }
  }
  r["overlap"] = best.overlap;
  r["vertical_overlap"] = best.wall;
  r["point_plane_rmse_m"] = best.rmse;
  r["distinct_score_gap"] = gap;
  r["accepted"] = best.overlap >= o.cfg["min_overlap"].as<double>(.48) &&
                  best.wall >= o.cfg["min_wall_overlap"].as<double>(.18) && best.rmse < .05 &&
                  gap >= o.cfg["min_score_gap"].as<double>(.025);
  std::cerr << r << best.t.matrix() << std::endl;
  return best.t;
}
