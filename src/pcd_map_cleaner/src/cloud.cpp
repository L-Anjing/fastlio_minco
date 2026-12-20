#include "common.hpp"
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <Eigen/Eigenvalues>
using PC = pcl::PointCloud<pcl::PointXYZ>;
struct Tree::Impl {
  PC::Ptr cloud{new PC};
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
};
Tree::Tree(const Points &points) : impl(std::make_shared<Impl>()) {
  impl->cloud->reserve(points.size());
  for (auto &v : points)
    impl->cloud->emplace_back(v.x(), v.y(), v.z());
  impl->tree.setInputCloud(impl->cloud);
}
int Tree::nearest(const V &p, double &distance) const {
  thread_local std::vector<int> idx(1);
  thread_local std::vector<float> d(1);
  impl->tree.nearestKSearch({float(p.x()), float(p.y()), float(p.z())}, 1, idx, d);
  distance = sqrt(d[0]);
  return idx[0];
}
V Tree::normal(const V &p, int count) const {
  std::vector<int> idx;
  std::vector<float> d;
  impl->tree.nearestKSearch({float(p.x()), float(p.y()), float(p.z())}, count, idx, d);
  M a = M::Zero();
  V sum = V::Zero();
  for (int i : idx) {
    V v = impl->cloud->at(i).getVector3fMap().cast<double>() - p;
    sum += v;
    a += v * v.transpose();
  }
  a -= sum * sum.transpose() / idx.size();
  return Eigen::SelfAdjointEigenSolver<M>(a).eigenvectors().col(0);
}

Cloud read_cloud(fs::path path, bool raw) {
  pcl::PCLPointCloud2 blob;
  require(pcl::io::loadPCDFile(path.string(), blob) == 0, "PCD read failed: " + path.string());
  Cloud c;
  const size_t count = size_t(blob.width) * blob.height;
  c.stride = blob.point_step;
  require(count >= 20 && count * c.stride == blob.data.size(), "invalid cloud size");
  auto offset = [&](std::string name) {
    for (auto &f : blob.fields)
      if (f.name == name && f.datatype == pcl::PCLPointField::FLOAT32)
        return int(f.offset);
    return -1;
  };
  int x = offset("x"), y = offset("y"), z = offset("z"), ii = offset("intensity");
  require(std::min({x, y, z}) >= 0, "XYZ must be float32");
  if (raw) {
    std::ifstream f(path, std::ios::binary);
    std::string line;
    while (std::getline(f, line)) {
      if (!line.empty() && line.back() == '\r')
        line.pop_back();
      if (line.rfind("DATA", 0) == 0)
        break;
      if (line.rfind("WIDTH", 0) && line.rfind("HEIGHT", 0) && line.rfind("POINTS", 0))
        c.header += line + "\n";
    }
    require(line == "DATA binary" && fs::file_size(path) == size_t(f.tellg()) + count * c.stride,
            "input must be an intact uncompressed binary PCD");
  }
  c.pts.reserve(count);
  for (size_t i = 0; i < count; ++i) {
    auto get = [&](int off) {
      float v;
      std::memcpy(&v, blob.data.data() + i * c.stride + off, 4);
      return v;
    };
    V v(get(x), get(y), get(z));
    require(v.allFinite() && v.cwiseAbs().maxCoeff() < 1e7, "invalid coordinate");
    c.pts.push_back(v);
    if (ii >= 0 && raw)
      c.intensity.push_back(get(ii));
  }
  if (raw)
    c.raw.swap(blob.data);
  return c;
}
void write_prior(fs::path path, const Points &points, const Pose &t) {
  PC cloud;
  for (auto &v : points) {
    V a = t * v;
    cloud.emplace_back(a.x(), a.y(), a.z());
  }
  require(pcl::io::savePCDFileBinary(path.string(), cloud) == 0, "prior output failed");
}
void save_cloud(const Options &o, const Cloud &c, const std::vector<Label> &labels,
                Json::Value &report) {
  auto subset = [&](std::string name, auto select) {
    size_t n = std::count_if(labels.begin(), labels.end(), select);
    auto path = o.out / name;
    std::ofstream f(path, std::ios::binary);
    f.exceptions(std::ios::badbit | std::ios::failbit);
    auto header = c.header;
    auto pos = header.find("VIEWPOINT");
    header.insert(pos == std::string::npos ? header.size() : pos,
                  "WIDTH " + std::to_string(n) + "\nHEIGHT 1\n");
    f << header << "POINTS " << n << "\nDATA binary\n";
    for (size_t i = 0; i < labels.size(); ++i)
      if (select(labels[i]))
        f.write(reinterpret_cast<const char *>(c.raw.data() + i * c.stride), c.stride);
    f.close();
    if (n) {
      pcl::PCLPointCloud2 check;
      require(pcl::io::loadPCDFile(path.string(), check) == 0 && check.width == n &&
                  check.point_step == c.stride,
              "readback failed");
      size_t j = 0;
      for (size_t i = 0; i < labels.size(); ++i)
        if (select(labels[i])) {
          require(
              !memcmp(check.data.data() + j++ * c.stride, c.raw.data() + i * c.stride, c.stride),
              "record mismatch");
        }
    }
    return int(n);
  };
  report["retained"] = subset("scans_cleaned.pcd", [](Label l) { return l < Extra; });
  report["removed"] = subset("removed.pcd", [](Label l) { return l >= Extra; });
  report["uncertain"] = subset("uncertain.pcd", [](Label l) { return l == Review; });
  report["pcl_readback_verified"] = true;
  std::ofstream f(o.out / "comparison.pcd", std::ios::binary);
  f.exceptions(std::ios::badbit | std::ios::failbit);
  f << "VERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH "
    << labels.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << labels.size()
    << "\nDATA binary\n";
  const uint32_t colors[] = {0x8296ac, 0x37c495, 0xffba30, 0xf34944, 0xe25bce, 0xff6022};
  for (size_t i = 0; i < labels.size(); ++i) {
    Eigen::Vector3f v = c.pts[i].cast<float>();
    f.write(reinterpret_cast<const char *>(v.data()), 12);
    f.write(reinterpret_cast<const char *>(&colors[labels[i]]), 4);
  }
  f.close();
}
