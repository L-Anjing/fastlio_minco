#include "common.hpp"
#include <opencv2/imgproc.hpp>

namespace {
struct Face {
  V a, b, c, n;
  bool seen = false;
  double squared(const V &p) const {
    // Closest point on a bounded triangle, including all edge Voronoi regions.
    double d = (p - a).dot(n);
    V q = p - d * n;
    double best = 1e30;
    bool inside = true;
    const V *verts[] = {&a, &b, &c, &a};
    for (int i = 0; i < 3; ++i) {
      V u = *verts[i + 1] - *verts[i], v = q - *verts[i];
      if (u.cross(v).dot(n) < 0)
        inside = false;
      best = std::min(best, (v - u * std::clamp(u.dot(v) / u.squaredNorm(), 0., 1.)).squaredNorm());
    }
    return d * d + (inside ? 0 : best);
  }
};
std::vector<Face> mesh(const Options &o) {
  std::ifstream f(o.mesh, std::ios::binary);
  f.seekg(80);
  uint32_t count = 0;
  f.read(reinterpret_cast<char *>(&count), 4);
  require(f && 84 + 50ull * count == fs::file_size(o.mesh), "expected binary STL");
  std::vector<Face> faces;
  for (unsigned i = 0; i < count; ++i) {
    float buf[12];
    f.read(reinterpret_cast<char *>(buf), 48);
    f.ignore(2);
    auto vertex = [&](int off) -> V {
      return Eigen::Map<Eigen::Vector3f>(buf + off).cast<double>() * o.scale;
    };
    Face t{vertex(3), vertex(6), vertex(9), V::Zero()};
    require(t.a.allFinite() && t.b.allFinite() && t.c.allFinite(), "invalid STL");
    t.n = (t.b - t.a).cross(t.c - t.a);
    if (t.n.norm() < 1e-12)
      continue;
    t.n.normalize();
    faces.push_back(t);
  }
  return faces;
}
} // namespace
struct Surface::Impl {
  V low;
  double step;
  cv::Mat covered, outer, inside;
  std::vector<Face> faces;
  std::vector<std::vector<int>> bins;
  int cols, rows;
  double pitch;
  std::vector<Points> levels;
  Points prior, normals;
  std::unique_ptr<Tree> tree;
  cv::Point pixel(const V &p) const {
    return {int(lround((p.x() - low.x()) / step)), int(lround((p.y() - low.y()) / step))};
  }
  cv::Point cell(const V &p) const {
    return {int(floor((p.x() - low.x()) / pitch)), int(floor((p.y() - low.y()) / pitch))};
  }
  int index(cv::Point a) const { return a.y * cols + a.x; }
  bool valid(cv::Point a) const { return a.x >= 0 && a.y >= 0 && a.x < cols && a.y < rows; }
};
Surface::Surface(const Options &o, const Points &prior, Json::Value &report)
    : impl(std::make_shared<Impl>()) {
  auto &s = *impl;
  V lo = prior[0], hi = lo;
  for (auto &p : prior) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  s.step = o.cfg["boundary_resolution"].as<double>(.01);
  require(s.step > 0 && (hi - lo).head<2>().maxCoeff() / s.step < 12000,
          "check boundary_resolution");
  s.low = lo - V::Constant(.4);
  auto last = s.pixel(hi + V::Constant(.4));
  s.covered = cv::Mat::zeros(last.y + 1, last.x + 1, CV_8U);
  s.pitch = std::max(.12, o.far);
  auto end = s.cell(hi + V::Constant(.4));
  s.cols = end.x + 1;
  s.rows = end.y + 1;
  s.bins.resize(s.cols * s.rows);
  s.levels.resize(s.bins.size());
  for (auto &p : prior)
    s.levels[s.index(s.cell(p))].push_back(p);
  if (!o.mesh.empty()) {
    s.faces = mesh(o);
    // Spatial index for exact distances in the protection/candidate band.
    for (size_t i = 0; i < s.faces.size(); ++i) {
      auto &t = s.faces[i];
      cv::Point a[] = {s.pixel(t.a), s.pixel(t.b), s.pixel(t.c)};
      cv::fillConvexPoly(s.covered, a, 3, 255);
      auto l = s.cell(t.a.cwiseMin(t.b).cwiseMin(t.c));
      auto h = s.cell(t.a.cwiseMax(t.b).cwiseMax(t.c));
      for (int y = std::max(0, l.y - 1); y <= std::min(s.rows - 1, h.y + 1); ++y)
        for (int x = std::max(0, l.x - 1); x <= std::min(s.cols - 1, h.x + 1); ++x)
          s.bins[s.index({x, y})].push_back(i);
    }
    // A sample on the triangle is direct evidence that the STL face survived visibility filtering.
    int matched = 0;
    for (auto &p : prior) {
      bool ok = false;
      for (int id : s.bins[s.index(s.cell(p))]) {
        auto &t = s.faces[id];
        if (std::abs((p - t.a).dot(t.n)) < .001 && t.squared(p) < 1e-6) {
          t.seen = true;
          ok = true;
        }
      }
      matched += ok;
    }
    report["mesh_sample_match"] = double(matched) / prior.size();
    require(matched > .85 * prior.size(), "incompatible mesh and prior; check units and frame");
    for (auto &bin : s.bins)
      bin.erase(std::remove_if(bin.begin(), bin.end(), [&](int i) { return !s.faces[i].seen; }),
                bin.end());
  } else {
    s.prior = prior;
    s.tree = std::make_unique<Tree>(prior);
    for (auto &p : prior) {
      s.covered.at<uint8_t>(s.pixel(p)) = 255;
      s.normals.push_back(s.tree->normal(p));
    }
    int radius = std::max(1, int(ceil(o.cfg["close_radius"].as<double>(.06) / s.step)));
    cv::morphologyEx(
        s.covered, s.covered, cv::MORPH_CLOSE,
        cv::getStructuringElement(cv::MORPH_ELLIPSE, {2 * radius + 1, 2 * radius + 1}));
  }
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(s.covered, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  s.outer = cv::Mat::zeros(s.covered.size(), CV_8U);
  for (auto &c : contours)
    if (cv::contourArea(c) * s.step * s.step > .05)
      cv::fillPoly(s.outer, std::vector<std::vector<cv::Point>>{c}, 255);
  auto polygon = [&](YAML::Node node) {
    std::vector<cv::Point> poly;
    for (auto v : node)
      poly.push_back(s.pixel(V(v[0].as<double>(), v[1].as<double>(), 0)));
    require(poly.size() >= 3, "polygon requires 3+ vertices");
    return std::vector<std::vector<cv::Point>>{poly};
  };
  if (o.cfg["boundary"]) {
    s.outer.setTo(0);
    cv::fillPoly(s.outer, polygon(o.cfg["boundary"]), 255);
  }
  if (o.cfg["protect"])
    for (auto p : o.cfg["protect"])
      cv::fillPoly(s.outer, polygon(p), 0);
  cv::Mat d;
  cv::distanceTransform(s.outer, d, cv::DIST_L2, cv::DIST_MASK_PRECISE);
  s.inside = d > (o.margin / s.step + 1);
  require(cv::countNonZero(s.inside) > 0, "no interior after edge protection");
  report["interior_m2"] = cv::countNonZero(s.inside) * s.step * s.step;
}
int Surface::region(const V &p) const {
  auto &s = *impl;
  auto a = s.pixel(p);
  if (!cv::Rect(0, 0, s.inside.cols, s.inside.rows).contains(a) || !s.inside.at<uint8_t>(a))
    return 0;
  return s.covered.at<uint8_t>(a) ? 1 : 2;
}
double Surface::distance(const V &p) const {
  auto &s = *impl;
  if (s.tree) {
    double d;
    int i = s.tree->nearest(p, d);
    V v = p - s.prior[i];
    double normal = std::abs(v.dot(s.normals[i]));
    return std::max(normal, d - .025);
  }
  double best = s.pitch * s.pitch;
  auto a = s.cell(p);
  if (s.valid(a))
    for (int i : s.bins[s.index(a)]) {
      auto &t = s.faces[i];
      double d = (p - t.a).dot(t.n);
      if (d * d < best)
        best = std::min(best, t.squared(p));
    }
  return sqrt(best);
}
double Surface::support(const V &p) const {
  auto &s = *impl;
  auto c = s.cell(p);
  // Seek a supported height mode below the object, not the topmost return in its column.
  for (int r : {0, 1, 3}) {
    std::map<int, int> hist;
    for (int y = c.y - r; y <= c.y + r; y++)
      for (int x = c.x - r; x <= c.x + r; x++)
        if (s.valid({x, y}))
          for (const auto &q : s.levels[s.index({x, y})])
            if (q.z() < p.z() + .04)
              ++hist[int(lround(q.z() / .025))];
    int count = 0;
    for (auto [k, n] : hist)
      count = std::max(count, n);
    if (count >= 4)
      for (auto it = hist.rbegin(); it != hist.rend(); ++it)
        if (it->second >= std::max(4, int(.35 * count)))
          return it->first * .025;
  }
  return NAN;
}
// Restrict close-to-ground removal to locally flat CAD patches. The support
// histogram is quantized and cannot by itself distinguish a tread from a riser.
double Surface::flatHeight(const V &xy, double level, double radius) const {
  const auto &s = *impl;
  auto c = s.cell(xy);
  int r = int(std::ceil(radius / s.pitch));
  double low = 1e9, high = -1e9;
  int count = 0;
  for (int y = c.y - r; y <= c.y + r; ++y)
    for (int x = c.x - r; x <= c.x + r; ++x) {
      if (!s.valid({x, y}))
        continue;
      for (const auto &p : s.levels[s.index({x, y})]) {
        if ((p - xy).head<2>().squaredNorm() > radius * radius || std::abs(p.z() - level) > .30)
          continue;
        low = std::min(low, p.z());
        high = std::max(high, p.z());
        if (high - low > .010)
          return NAN;
        ++count;
      }
    }
  if (count < 5 || std::abs((low + high) * .5 - level) > .025)
    return NAN;
  return .5 * (low + high);
}

void Surface::save(YAML::Emitter &y) const {
  auto &s = *impl;
  for (auto &layer : std::map<std::string, cv::Mat>{
           {"boundary", s.outer}, {"effective", s.inside}, {"coverage", s.covered}}) {
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(layer.second, contours, hierarchy, cv::RETR_TREE, cv::CHAIN_APPROX_SIMPLE);
    y << YAML::Key << layer.first << YAML::Value << YAML::BeginSeq;
    for (size_t i = 0; i < contours.size(); ++i) {
      y << YAML::BeginMap << YAML::Key << "parent" << YAML::Value << hierarchy[i][3] << YAML::Key
        << "xy" << YAML::Value << YAML::BeginSeq;
      for (auto p : contours[i])
        y << YAML::Flow << YAML::BeginSeq << s.low.x() + p.x * s.step << s.low.y() + p.y * s.step
          << YAML::EndSeq;
      y << YAML::EndSeq << YAML::EndMap;
    }
    y << YAML::EndSeq;
  }
}
