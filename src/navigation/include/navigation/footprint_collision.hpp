#pragma once

#include <cmath>
#include <cstdint>
#include <numbers>

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace navigation
{
// Obstacles occupy whole cells. Input positions are in map metres, not cell centres.
class FootprintCollision
{
public:
  using Point = Eigen::Vector2d;

  FootprintCollision(
    const cv::Mat1b & free, const Point & origin, double resolution,
    double half_length, double half_width)
  : free_(free), origin_(origin), r_(resolution), length_(half_length), width_(half_width),
    radius_(std::hypot(half_length, half_width)) {}

  bool clear(const Point & p, double yaw, double pad = 0.) const
  {
    if (!p.allFinite() || !std::isfinite(yaw) || !std::isfinite(pad) || pad < 0.) {return false;}
    const Point local = p - origin_;
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double l = length_ + pad, w = width_ + pad;
    const Point extent(std::abs(c) * l + std::abs(s) * w, std::abs(s) * l + std::abs(c) * w);
    // The map X/Y separating axes bound the candidate cells. Contact counts as collision.
    const Point lo = (local - extent - Point::Constant(1e-8)) / r_;
    const Point hi = (local + extent + Point::Constant(1e-8)) / r_;
    if (lo.x() < 0 || lo.y() < 0 || hi.x() >= free_.cols || hi.y() >= free_.rows) {
      return false;
    }
    // Project each occupied square onto both body axes (separating axis test).
    const double cell = .5 * r_ * (std::abs(c) + std::abs(s)) + 1e-8;
    for (int y = static_cast<int>(lo.y()); y <= static_cast<int>(hi.y()); ++y) {
      const auto * row = free_.ptr<uint8_t>(y);
      const double dy = (y + .5) * r_ - local.y();
      for (int x = static_cast<int>(lo.x()); x <= static_cast<int>(hi.x()); ++x) {
        if (row[x]) {continue;}
        const double dx = (x + .5) * r_ - local.x();
        if (std::abs(dx * c + dy * s) <= l + cell && std::abs(dy * c - dx * s) <= w + cell) {
          return false;
        }
      }
    }
    return true;
  }

  // Bound the entire linear move and shortest yaw interpolation by a padded
  // midpoint footprint. Subdivide ambiguous intervals, failing closed at 1 mm.
  bool sweep(const Point & a, double yaw_a, const Point & b, double yaw_b) const
  {
    if (!std::isfinite(yaw_a) || !std::isfinite(yaw_b)) {return false;}
    const double turn = std::remainder(yaw_b - yaw_a, 2. * std::numbers::pi);
    const double pad = .5 * ((b - a).norm() + radius_ * std::abs(turn));
    if (!std::isfinite(pad)) {return false;}
    const Point mid = .5 * (a + b);
    const double yaw = yaw_a + .5 * turn;
    if (clear(mid, yaw, pad)) {return true;}
    if (pad <= .001 || !clear(mid, yaw)) {return false;}
    return sweep(a, yaw_a, mid, yaw) && sweep(mid, yaw, b, yaw_b);
  }

private:
  cv::Mat1b free_;
  Point origin_;
  double r_, length_, width_, radius_;
};
}  // namespace navigation
