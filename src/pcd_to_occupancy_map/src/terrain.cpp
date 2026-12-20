#include "terrain.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <opencv2/imgproc.hpp>

namespace terrain
{
namespace
{
struct Link
{
  Point low, high;
  double width;
  int kind, mode, lower, upper;
  double score;
  Point axis() const {return (high - low) / cv::norm(high - low);}
  Point side() const {auto u = axis(); return {-u.y, u.x};}
  double length() const {return cv::norm(high - low);}
};

using Cells = std::vector<int>;
std::vector<Cells> components(const cv::Mat1b & mask)
{
  cv::Mat1i labels;
  std::vector<Cells> groups(cv::connectedComponents(mask, labels, 4));
  for (int i = 0; i < mask.rows * mask.cols; ++i) {
    if (labels(i)) {groups[labels(i)].push_back(i);}
  }
  return groups;
}

// Least squares over a local patch or a complete ramp, centred for stability.
struct Plane
{
  Point center, gradient;
  double z = 0., error = INFINITY;
};
Plane fit(const Grid & g, const Cells & cells)
{
  Plane p;
  if (cells.size() < 6) {return p;}
  for (int i : cells) {
    p.center += g.center(i);
    p.z += g.surface[i];
  }
  p.center /= static_cast<double>(cells.size());
  p.z /= cells.size();
  double xx = 0, yy = 0, xy = 0, xz = 0, yz = 0, zz = 0;
  for (int i : cells) {
    Point d = g.center(i) - p.center;
    double z = g.surface[i] - p.z;
    xx += d.x * d.x;
    yy += d.y * d.y;
    xy += d.x * d.y;
    xz += d.x * z;
    yz += d.y * z;
    zz += z * z;
  }
  double det = xx * yy - xy * xy;
  if (det <= 1e-12) {return p;}
  p.gradient = {(xz * yy - yz * xy) / det, (yz * xx - xz * xy) / det};
  p.error = std::sqrt(std::max(0., zz - p.gradient.dot({xz, yz})) / cells.size());
  return p;
}

double sample(const Grid & g, Point p)
{
  int i = g.index(p);
  return i < 0 ? NAN : g.surface[i];
}

// Score profiles across the full width, including both landings. Short 2-rise
// flights have only one intermediate tread, so no component area cut is used.
double support(const Grid & g, const Config & cfg, const Link & link)
{
  const double length = link.length();
  Point u = link.axis(), v = link.side();
  const double bottom = cfg.heights[link.lower], top = cfg.heights[link.upper];
  const int n = link.kind == 3 ? std::lround((top - bottom) / cfg.rise) :
    std::max(3, static_cast<int>(std::ceil(length / .12)));
  double total = 0;
  for (int k = 0; k <= n; ++k) {
    double s = link.kind == 3 ? (k - .5) * cfg.tread : length * k / n;
    if (k == 0) {s = -.16;}
    if (k == n) {s = length + .16;}
    double expected = bottom + (top - bottom) * k / n;
    double sum = 0;
    int count = 0;
    for (int j = -9; j <= 9; ++j) {
      Point xy = link.low + u * s + v * (j * link.width / 20.);
      double error = std::abs(sample(g, xy) - expected);
      if (link.kind == 3) {
        double span = cfg.tread * .28;
        error = (error + std::abs(sample(g, xy + u * span) - expected) +
          std::abs(sample(g, xy - u * span) - expected)) / 3;
      }
      double tol = link.kind == 3 ? cfg.rise_error + .025 : cfg.tolerance;
      if (error < tol) {sum += 1. - .5 * error / tol; ++count;}
    }
    if (count < 12) {return 0.;}
    total += sum / 19.;
  }
  return total / (n + 1);
}

std::vector<Link> detect(const Grid & g, const Config & cfg)
{
  std::vector<Link> candidates;
  const int w = g.width, h = g.height;
  const int r = std::max(1, static_cast<int>(std::round(cfg.radius / g.resolution)));
  cv::Mat1b slope(h, w, uint8_t(0));
  Cells patch;
  for (int i = 0; i < w * h; ++i) {
    if (!std::isfinite(g.surface[i])) {continue;}
    patch.clear();
    for (int y = std::max(0, i / w - r); y <= std::min(h - 1, i / w + r); ++y) {
      for (int x = std::max(0, i % w - r); x <= std::min(w - 1, i % w + r); ++x) {
        if (std::isfinite(g.surface[y * w + x])) {patch.push_back(y * w + x);}
      }
    }
    Plane p = fit(g, patch);
    double angle = std::atan(cv::norm(p.gradient)) * 180 / CV_PI;
    if (p.error <= cfg.residual && angle >= cfg.slope_min && angle <= cfg.slope_max) {
      slope(i) = 1;
    }
  }
  for (const auto & cells : components(slope)) {
    if (cells.size() * g.resolution * g.resolution < cfg.min_area) {continue;}
    Plane p = fit(g, cells);
    double grade = cv::norm(p.gradient);
    if (p.error > cfg.residual || grade < std::tan(cfg.slope_min * CV_PI / 180) ||
      grade > std::tan(cfg.slope_max * CV_PI / 180)) {continue;}
    // The transverse tilt of the platform can bias the gradient. Fit the
    // long axis of the observed strip and orient it towards its upper end.
    std::vector<cv::Point2f> strip;
    for (int i : cells) {
      strip.emplace_back(g.center(i));
    }
    cv::Vec4f line;
    cv::fitLine(strip, line, cv::DIST_L2, 0, .01, .01);
    Point u(line[0], line[1]);
    if (u.dot(p.gradient) < 0) {u = -u;}
    if (u.dot(p.gradient) < .96 * grade) {u = p.gradient / grade;}
    // Suppress sub-cell lateral jitter near a grid axis.
    if (std::abs(u.x) < .035) {u = {0, std::copysign(1., u.y)};}
    if (std::abs(u.y) < .035) {u = {std::copysign(1., u.x), 0};}
    grade = u.dot(p.gradient);
    for (int l = 0; l < 2; ++l) {
      if (p.z < cfg.heights[l] || p.z > cfg.heights[l + 1]) {continue;}
      Link b{p.center + u * ((cfg.heights[l] - p.z) / grade),
        p.center + u * ((cfg.heights[l + 1] - p.z) / grade), 2 * cfg.half_width, 2, 1, l, l + 1, 0};
      if (cells.size() * g.resolution * g.resolution < .3 * cfg.min_width * b.length()) {continue;}
      b.score = support(g, cfg, b);
      if (b.score > .61 && l == 0) {candidates.push_back(b);}
    }
  }
  for (int l = 0; l < 2; ++l) {
    double dz = cfg.heights[l + 1] - cfg.heights[l];
    int rises = std::lround(dz / cfg.rise);
    if (rises < 2 || std::abs(dz / rises - cfg.rise) > cfg.rise_error) {continue;}
    int mid = rises / 2;
    cv::Mat1b mask(h, w, uint8_t(0));
    for (int i = 0; i < w * h; ++i) {
      mask(i) = std::abs(g.surface[i] - cfg.heights[l] - mid * dz / rises) < cfg.rise_error + .015;
    }
    for (const auto & cells : components(mask)) {
      if (cells.size() * g.resolution * g.resolution < cfg.tread * cfg.min_width * .45) {continue;}
      Point center;
      for (int i : cells) {
        center += g.center(i);
      }
      center /= static_cast<double>(cells.size());
      Link best{};
      // Preserve the 10 cm longitudinal and 15 cm lateral search at finer resolutions.
      const int along = std::max(1L, std::lround(.10 / g.resolution));
      const int across = std::max(1L, std::lround(.15 / g.resolution));
      // Search the tread normal independently of grid orientation.
      for (int a = 0; a < 360; a += 3) {
        Point u(std::cos(a * CV_PI / 180), std::sin(a * CV_PI / 180)), v(-u.y, u.x);
        for (int dx = -along; dx <= along; ++dx) {
          for (int dy = -across; dy <= across; ++dy) {
            Point low = center + u * (dx * g.resolution - (mid - .5) * cfg.tread) + v *
              (dy * g.resolution);
            Link b{low, low + u * ((rises - 1) * cfg.tread), 2 * cfg.half_width, 3,
              l == 0 ? 2 : 3, l, l + 1, 0};
            b.score = support(g, cfg, b) - .24 * g.resolution * (std::abs(dx) + std::abs(dy));
            if (b.score > best.score) {best = b;}
          }
        }
      }
      if (best.score > .63) {candidates.push_back(best);}
    }
  }
  std::sort(
    candidates.begin(), candidates.end(), [](const Link & a, const Link & b) {
      return a.score > b.score;
    });
  return candidates;
}

void correct(std::vector<Link> & links, const Config & cfg)
{
  if (cfg.overrides.size() % 9) {
    throw std::invalid_argument("passage_overrides requires groups of 9");
  }
  for (size_t i = 0; i < cfg.overrides.size(); i += 9) {
    const double * p = cfg.overrides.data() + i;
    for (int j = 0; j < 9; ++j) {
      if (!std::isfinite(p[j]) || (j >= 5 && (p[j] != std::round(p[j]) || p[j] < 0 || p[j] > 3))) {
        throw std::invalid_argument("invalid passage value");
      }
    }
    Link b{{p[0], p[1]}, {p[2], p[3]}, p[4], int(p[5]), int(p[6]), int(p[7]), int(p[8]), 1.};
    if (b.kind < 2 || b.upper != b.lower + 1 || b.upper > 2 ||
      b.length() < .1 || b.width < cfg.min_width) {throw std::invalid_argument("invalid passage");}
    links.erase(
      std::remove_if(
        links.begin(), links.end(), [&](const Link & a) {
          return cv::norm((a.low + a.high - b.low - b.high) * .5) < b.width * .5;
        }), links.end());
    if (b.mode) {links.insert(links.begin(), b);}
  }
}
}  // namespace

Grid::Grid(int w, int h, double res, Point o)
: width(w), height(h), resolution(res), origin(o),
  surface(w * h, NAN), occupancy(w * h, -1), type(w * h, 0), direction(w * h, -1),
  level(w * h, -1), fences(w * h, 0)
{
  topology.region.resize(w * h);
  topology.passage.resize(w * h);
  topology.confidence.resize(w * h);
  topology.region_level.push_back(-1);
}

int Grid::index(Point p) const
{
  Point q = (p - origin) / resolution;
  if (!(q.x >= 0 && q.y >= 0 && q.x < width && q.y < height)) {return -1;}
  return int(q.y) * width + int(q.x);
}

Point Grid::center(int i) const
{
  return origin + Point(i % width + .5, i / width + .5) * resolution;
}

void Grid::build(
  const Config & cfg, std::vector<std::vector<float>> & samples,
  double min_z, double max_z)
{
  if (cfg.heights.size() != 3 ||
    !(cfg.heights[0] < cfg.heights[1] && cfg.heights[1] < cfg.heights[2]) ||
    !(cfg.cliff > 0 && cfg.tolerance > 0 && cfg.radius > 0 && cfg.slope_min > 0 &&
    cfg.slope_max > cfg.slope_min && cfg.slope_max < 90 && cfg.rise > 0 && cfg.tread > 0 &&
    cfg.half_width * 2 >= cfg.min_width && cfg.min_width > 0 && cfg.min_area > 0 &&
    cfg.min_points > 0 && cfg.z_max > cfg.z_min && cfg.z_min > 0 && min_z < max_z))
  {
    throw std::invalid_argument("invalid terrain priors");
  }
  if (samples.size() != surface.size() || cfg.heights.front() < min_z ||
    cfg.heights.back() > max_z || cfg.rise_error <= 0 || cfg.residual <= 0)
  {
    throw std::invalid_argument("invalid surface range, sample count or fit tolerance");
  }
  topology.level_heights = cfg.heights;
  const int n = width * height;
  // First supported height cluster, ignoring isolated lower outliers.
  for (int i = 0; i < n; ++i) {
    auto & z = samples[i];
    std::sort(z.begin(), z.end());
    auto end = std::upper_bound(z.begin(), z.end(), max_z);
    for (auto a = std::lower_bound(z.begin(), end, min_z); a != end; ) {
      auto b = std::upper_bound(a, end, *a + .055);
      if (b - a >= std::max<int>(std::min<int>(3, z.size()), z.size() * 0.30)) {
        surface[i] = a[(b - a) / 2];
        topology.confidence[i] = std::min(1., (b - a) / 5.);
        break;
      }
      a = b;
    }
  }
  const auto raw = surface;
  // Retain the 5 cm support radius for sparse cells on fine grids. Only
  // interpolate between observations, never propagate a filled height.
  constexpr int max_radius = 3;
  const int radius = std::clamp<int>(std::lround(.05 / resolution), 1, max_radius);
  for (int i = 0; i < n; ++i) {
    float z[(2 * max_radius + 1) * (2 * max_radius + 1)];
    for (int r = 1; r <= radius; ++r) {
      int count = 0;
      bool left = false, right = false, above = false, below = false;
      for (int y = std::max(0, i / width - r); y <= std::min(height - 1, i / width + r); ++y) {
        for (int x = std::max(0, i % width - r); x <= std::min(width - 1, i % width + r); ++x) {
          float v = raw[y * width + x];
          if (!std::isfinite(v)) {continue;}
          z[count++] = v;
          left |= x < i % width;
          right |= x > i % width;
          above |= y < i / width;
          below |= y > i / width;
        }
      }
      if (count >= 5 && (r == 1 || (left && right && above && below))) {
        std::sort(z, z + count);
        if (std::isfinite(raw[i]) || z[count - 2] - z[1] < cfg.cliff) {
          surface[i] = z[count / 2];
          if (!std::isfinite(raw[i])) {topology.confidence[i] = .25;}
        }
      }
      if (std::isfinite(surface[i])) {break;}
    }
    if (!std::isfinite(surface[i])) {continue;}
    for (int l = 0; l < 3; ++l) {
      if (std::abs(surface[i] - cfg.heights[l]) <= cfg.tolerance) {level[i] = l;}
    }
  }

  auto links = detect(*this, cfg);
  correct(links, cfg);
  std::vector<Link> accepted;
  // Extend the aligned footprint past the lip until the robot clears
  // the side walls. Upper gates share a small landing.
  auto entry = [](const Link & b) {return b.lower == 0 ? .72 : .35;};
  auto exit = [](const Link & b) {return b.lower == 0 ? .10 : .35;};
  auto & passage = topology.passage;
  auto & region = topology.region;
  std::vector<double> obstacle_base(surface.begin(), surface.end());
  for (const auto & b : links) {
    const Point u = b.axis(), v = b.side();
    const double len = b.length();
    int lo = index(b.low - u * (entry(b) + resolution)),
      hi = index(b.high + u * (exit(b) + resolution));
    if (lo < 0 || hi < 0 || level[lo] != b.lower || level[hi] != b.upper) {continue;}
    Cells body, sides;
    bool overlap = false;
    for (int i = 0; i < n; ++i) {
      Point d = center(i) - b.low;
      double t = d.dot(u), a = std::abs(d.dot(v));
      if (t < -entry(b) || t > len + exit(b) || a > b.width / 2 + resolution) {continue;}
      if (a <= b.width / 2) {
        if (passage[i]) {overlap = true; break;}
        body.push_back(i);
      } else if (t >= 0 && t <= len) {sides.push_back(i);}
    }
    if (overlap || body.empty()) {continue;}
    accepted.push_back(b);
    for (int i : sides) {
      fences[i] = 100;
    }
    for (int i : body) {
      double t = (center(i) - b.low).dot(u);
      passage[i] = accepted.size();
      type[i] = b.kind;
      level[i] = -1;
      double angle = std::atan2(u.y, u.x);
      direction[i] = std::lround((angle < 0 ? angle + 2 * CV_PI : angle) * 50 / CV_PI);
      // At a measured riser only the returns up to the next tread belong
      // to the structure. Never exempt the entire passage from obstacles.
      double base = cfg.heights[b.lower];
      if (b.kind == 3) {
        base += std::clamp(
          std::floor((t + 2.5 * resolution) / cfg.tread) + 1., 0.,
          std::round((cfg.heights[b.upper] - base) / cfg.rise)) * cfg.rise;
      } else {
        base += std::clamp(t / len, 0., 1.) * (cfg.heights[b.upper] - base);
      }
      obstacle_base[i] = base;
      // Mixed returns on vertical risers can have no dominant horizontal
      // cluster. Recover only cells supported by the fitted tread height.
      if (b.kind == 3 && !std::isfinite(surface[i])) {
        const auto & z = samples[i];
        for (double expected : {base, base - cfg.rise}) {
          if (std::upper_bound(z.begin(), z.end(), expected + .04) -
            std::lower_bound(z.begin(), z.end(), expected - .04) >= 3)
          {
            surface[i] = expected;
            topology.confidence[i] = .4;
            break;
          }
        }
      }
    }
  }

  for (int i = 0; i < n; ++i) {
    if (!std::isfinite(surface[i])) {continue;}
    const auto & z = samples[i];
    double base = obstacle_base[i];
    auto end = std::upper_bound(z.begin(), z.end(), base + cfg.z_max);
    bool obstacle = false;
    for (auto it = std::lower_bound(z.begin(), end, base + cfg.z_min); end - it >= cfg.min_points;
      ++it)
    {
      if (it[cfg.min_points - 1] - *it < .06) {obstacle = true; break;}
    }
    if (obstacle) {
      occupancy[i] = 100;
    } else if (level[i] < 0 && !passage[i]) {
      fences[i] = 100;
    } else {occupancy[i] = 0;}
    if (passage[i]) {continue;}
    for (int off : {1, width, width + 1, width - 1}) {
      int j = i + off;
      if (j >= n || std::abs(i % width - j % width) > 1 || passage[j] ||
        !std::isfinite(surface[j])) {continue;}
      if (std::abs(surface[i] - surface[j]) > cfg.cliff) {
        fences[surface[i] > surface[j] ? i : j] = 100;
      }
    }
  }
  // Close small breaks in ledges, but never bridge a verified opening.
  cv::Mat1b closed;
  cv::morphologyEx(
    cv::Mat1b(height, width, reinterpret_cast<uint8_t *>(fences.data())),
    closed, cv::MORPH_CLOSE, cv::Mat());
  for (int i = 0; i < n; ++i) {
    if (!passage[i] && closed(i)) {fences[i] = 100;}
    if (occupancy[i] == 100) {fences[i] = 0;}
    if (fences[i]) {occupancy[i] = 100;}
    if (occupancy[i] != 0) {
      type[i] = occupancy[i] == 100 ? 1 : 0;
      direction[i] = -1;
      level[i] = -1;
      passage[i] = 0;
    }
  }
  for (int l = 0; l < 3; ++l) {
    cv::Mat1b mask(height, width);
    for (int i = 0; i < n; ++i) {
      mask(i) = level[i] == l;
    }
    for (const auto & cells : components(mask)) {
      if (cells.empty()) {continue;}
      auto plane = fit(*this, cells);
      if (cells.size() * resolution * resolution < cfg.min_area || plane.error > cfg.tolerance ||
        std::atan(cv::norm(plane.gradient)) * 180 / CV_PI > cfg.slope_min)
      {
        for (int i : cells) {
          level[i] = -1; type[i] = 1; occupancy[i] = 100; fences[i] = 100;
        }
        continue;
      }
      for (int i : cells) {
        region[i] = topology.region_level.size();
      }
      topology.region_level.push_back(l);
    }
  }
  std::vector<uint32_t> ids(accepted.size() + 1);
  // Do not publish an arc through a wall, a hole or a disconnected tread.
  cv::Mat1b open(height, width);
  for (int i = 0; i < n; ++i) {
    open(i) = passage[i] != 0;
  }
  cv::Mat1i connected;
  cv::connectedComponents(open, connected, 4);
  for (size_t j = 0; j < accepted.size(); ++j) {
    const auto & b = accepted[j];
    Point low = b.low - b.axis() * entry(b), high = b.high + b.axis() * exit(b);
    pcd_to_occupancy_map::msg::Passage msg;
    int lo = index(low - b.axis() * resolution), hi = index(high + b.axis() * resolution);
    int from = index(low + b.axis() * resolution), to = index(high - b.axis() * resolution);
    if (lo < 0 || hi < 0 || from < 0 || to < 0 || passage[from] != j + 1 || passage[to] != j + 1 ||
      connected(from) != connected(to)) {continue;}
    msg.lower_region = region[lo];
    msg.upper_region = region[hi];
    if (!msg.lower_region || !msg.upper_region) {continue;}
    msg.type = b.kind;
    msg.allow_up = b.mode & 1;
    msg.allow_down = b.mode & 2;
    msg.lower_x = low.x;
    msg.lower_y = low.y;
    msg.upper_x = high.x;
    msg.upper_y = high.y;
    msg.width = b.width;
    topology.passages.push_back(msg);
    ids[j + 1] = topology.passages.size();
  }
  for (int i = 0; i < n; ++i) {
    if (!passage[i]) {continue;}
    passage[i] = ids[passage[i]];
    if (!passage[i]) {
      type[i] = 1; direction[i] = -1; occupancy[i] = 100; fences[i] = 100;
    }
  }
}
}  // namespace terrain
