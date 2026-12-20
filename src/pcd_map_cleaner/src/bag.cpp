#include "common.hpp"
#include <rosbag2_cpp/reader.hpp>
#include <rclcpp/serialization.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <Eigen/SVD>
namespace {
using Msg = livox_ros_driver2::msg::CustomMsg;
struct Return {
  V v;
  uint32_t time;
  uint8_t intensity;
};
// The origin of the short rigid scan segment in the original map frame.
bool fit(const std::vector<Return> &p, const Cloud &c, size_t off, size_t l, size_t h, V &origin,
         double &error) {
  std::vector<size_t> ids;
  for (size_t i = l; i < h; ++i)
    if (p[i].intensity == c.intensity[off + i] && (i == l || p[i - 1].time != p[i].time) &&
        (i + 1 == h || p[i + 1].time != p[i].time))
      ids.push_back(i);
  if (ids.size() < 60)
    return false;
  for (int iter = 0; iter < 2; ++iter) {
    V a = V::Zero(), b = a;
    for (size_t i : ids) {
      a += p[i].v;
      b += c.pts[off + i];
    }
    a /= ids.size();
    b /= ids.size();
    M cross = M::Zero();
    for (size_t i : ids)
      cross.noalias() += (c.pts[off + i] - b) * (p[i].v - a).transpose();
    Eigen::JacobiSVD<M> svd(cross, Eigen::ComputeFullU | Eigen::ComputeFullV);
    if (svd.singularValues()[1] < .001 * ids.size())
      return false;
    M u = svd.matrixU(), v = svd.matrixV();
    if (u.determinant() * v.determinant() < 0)
      u.col(2) *= -1;
    M r = u * v.transpose();
    origin = b - r * a;
    std::vector<std::pair<double, size_t>> errors;
    for (size_t i : ids)
      errors.emplace_back((r * p[i].v + origin - c.pts[off + i]).norm(), i);
    std::sort(errors.begin(), errors.end());
    size_t n = errors.size() * 95 / 100;
    error = errors[n - 1].first;
    ids.clear();
    for (size_t i = 0; i < n; i++)
      ids.push_back(errors[i].second);
  }
  return error < .02;
}
// Dense pointer lookup only inside the candidate bounding volume. Limit memory
// on very large sites by falling back to sparse lookup.
struct Rays {
  Grid<Vote> &work;
  V lo = V::Constant(1e9), high = -lo;
  double res;
  Key base;
  int nx, ny;
  std::vector<Vote *> cells;
  size_t index(Key k) const {
    return (size_t(k[2] - base[2]) * ny + k[1] - base[1]) * nx + k[0] - base[0];
  }
  Rays(Grid<Vote> &g, double voxel) : work(g), res(voxel) {
    for (auto &kv : g) {
      V c = center(kv.first, res);
      lo = lo.cwiseMin(c);
      high = high.cwiseMax(c);
    }
    lo.array() -= res;
    high.array() += res;
    base = key(lo, res);
    auto end = key(high, res);
    nx = end[0] - base[0] + 1;
    ny = end[1] - base[1] + 1;
    if (index(end) < 30000000) {
      cells.resize(index(end) + 1);
      for (auto &kv : g)
        cells[index(kv.first)] = &kv.second;
    }
  }
  void cast(const V &origin, const V &hit, int frame) {
    V diff = hit - origin;
    double len = diff.norm();
    if (len < .35)
      return;
    V dir = diff / len;
    double a = .2, b = len - .13;
    for (int i = 0; i < 3; i++) {
      if (std::abs(dir[i]) < 1e-10) {
        if (origin[i] < lo[i] || origin[i] > high[i])
          return;
        continue;
      }
      double l = (lo[i] - origin[i]) / dir[i], h = (high[i] - origin[i]) / dir[i];
      a = std::max(a, std::min(l, h));
      b = std::min(b, std::max(l, h));
    }
    for (double t = a; t < b; t += .7 * res) {
      auto k = key(origin + t * dir, res);
      Vote *v = nullptr;
      if (!cells.empty())
        v = cells[index(k)];
      else {
        auto it = work.find(k);
        if (it != work.end())
          v = &it->second;
      }
      if (!v || v->last_free == frame || v->last_occ == frame)
        continue;
      if ((center(k, res) - origin).cross(dir).squaredNorm() > .36 * res * res)
        continue;
      v->last_free = frame;
      ++v->free;
    }
  }
};
} // namespace
void vote_bag(const Options &o, const Cloud &c, Grid<Vote> &votes, Json::Value &report) {
  report["mode"] = "single";
  if (o.bag.empty() || votes.empty())
    return;
  try {
    auto cfg = o.cfg["bag"];
    require(cfg && !c.intensity.empty(), "bag config and intensity required");
    int lines = cfg["lines"].as<int>(), filter = cfg["filter_num"].as<int>(),
        skip = cfg["skip"].as<int>();
    require(filter > 0 && skip >= 0, "invalid sampling parameters");
    auto rotation = cfg["rotation"].as<std::vector<double>>();
    require(rotation.size() == 9, "expected rotation matrix");
    M r = Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(rotation.data());
    V trans = vec(cfg["translation"]), lower = vec(cfg["box_min"]), upper = vec(cfg["box_max"]);
    rosbag2_cpp::Reader reader;
    reader.open(o.bag.string());
    std::string topic = cfg["topic"].as<std::string>();
    bool correct = false;
    for (auto &info : reader.get_all_topics_and_types())
      if (info.name == topic && info.type == "livox_ros_driver2/msg/CustomMsg")
        correct = true;
    require(correct, "Livox CustomMsg topic missing");
    rosbag2_storage::StorageFilter topics;
    topics.topics.push_back(topic);
    reader.set_filter(topics);
    rclcpp::Serialization<Msg> decoder;
    Grid<Vote> staged = votes;
    Rays rays(staged, o.res);
    size_t off = 0, matched = 0, used = 0;
    int frame = 0, windows = 0, valid = 0;
    std::vector<double> residuals;
    while (reader.has_next()) {
      auto bag_msg = reader.read_next();
      if (++frame <= skip)
        continue;
      Msg msg;
      rclcpp::SerializedMessage bytes(*bag_msg->serialized_data);
      decoder.deserialize_message(&bytes, &msg);
      std::vector<Return> p;
      int n = 0;
      for (size_t i = 1; i < std::min<size_t>(msg.point_num, msg.points.size()); ++i) {
        auto &a = msg.points[i];
        if (a.line >= lines || (a.tag & 0x30) > 0x10 || ++n % filter)
          continue;
        V v(a.x, a.y, a.z), robot = r * v + trans;
        if ((robot.array() >= lower.array()).all() && (robot.array() <= upper.array()).all())
          continue;
        if (v.cwiseAbs().maxCoeff() > 1e-7)
          p.push_back({v, a.offset_time, a.reflectivity});
      }
      require(off + p.size() <= c.pts.size(), "bag longer than map");
      std::stable_sort(p.begin(), p.end(), [](auto &a, auto &b) { return a.time < b.time; });
      std::array<int, 256> hist{};
      for (size_t i = 0; i < p.size(); i++) {
        auto intensity = c.intensity[off + i];
        require(intensity >= 0 && intensity <= 255 && intensity == floor(intensity),
                "invalid Livox intensity");
        ++hist[p[i].intensity];
        --hist[int(intensity)];
        matched += intensity == p[i].intensity;
        auto it = staged.find(key(c.pts[off + i], o.res));
        if (it != staged.end() && it->second.last_occ != frame) {
          it->second.last_occ = frame;
          ++it->second.occupied;
        }
      }
      require(std::all_of(hist.begin(), hist.end(), [](int x) { return x == 0; }),
              "frame histogram mismatch at " + std::to_string(frame));
      for (size_t l = 0, h; l < p.size(); l = h) {
        h = l + 1;
        while (h < p.size() && p[h].time - p[l].time < 5000000)
          ++h;
        ++windows;
        V origin;
        double error;
        if (!fit(p, c, off, l, h, origin, error))
          continue;
        ++valid;
        residuals.push_back(error);
        for (size_t i = l; i < h; ++i)
          if (p[i].intensity == c.intensity[off + i]) {
            rays.cast(origin, c.pts[off + i], frame);
            ++used;
          }
      }
      off += p.size();
    }
    report["frames"] = frame - skip;
    report["intensity_matches"] = int(matched);
    report["windows"] = windows;
    report["valid_windows"] = valid;
    report["rays"] = int(used);
    report["median_window_p95_m"] = median(residuals);
    require(off == c.pts.size() && matched > .98 * off && used > .55 * off,
            "insufficient count, intensity or geometry agreement");
    votes.swap(staged);
    report["mode"] = "bag";
  } catch (const std::exception &e) {
    report["fallback"] = e.what();
    std::cerr << "Bag rejected; using single map: " << e.what() << std::endl;
  }
}
