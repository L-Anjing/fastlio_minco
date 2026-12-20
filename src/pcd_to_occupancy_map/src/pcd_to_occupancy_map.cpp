#include "terrain.hpp"
#include <opencv2/imgproc.hpp>
#include <cstring>
#include <sensor_msgs/msg/image.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class PcdToOccupancyMap : public rclcpp::Node
{
public:
  PcdToOccupancyMap()
  : rclcpp::Node("pcd_to_occupancy_map")
  {
    pcd_file_ = declare_parameter<std::string>("pcd_file", "");
    resolution_ = declare_parameter<double>("resolution", 0.03);
    // 只影响 /map 的未知值显示，规划时仍要求区域或通道证据。
    mark_unknown_ = declare_parameter<bool>("mark_unknown", true);
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    topic_ = declare_parameter<std::string>("occupancy_topic", "/map");
    save_prefix_ = declare_parameter<std::string>("save_prefix", "");
    auto_terrain_ = declare_parameter<bool>("auto_terrain", true);
    terrain_type_topic_ = declare_parameter<std::string>(
      "terrain_type_topic", "/terrain/type");
    terrain_direction_topic_ = declare_parameter<std::string>(
      "terrain_direction_topic", "/terrain/direction");
    // RViz 按平台层级、通道类型和障碍来源着色。
    terrain_cloud_topic_ = declare_parameter<std::string>(
      "terrain_cloud_topic", "/terrain/colored");
    surface_z_min_ = declare_parameter<double>("surface_z_min", -0.30);
    surface_z_max_ = declare_parameter<double>("surface_z_max", 1.20);
    terrain::Config cfg;
    cfg.z_min = declare_parameter("z_min", cfg.z_min);
    cfg.z_max = declare_parameter("z_max", cfg.z_max);
    cfg.min_points = declare_parameter("min_points_per_cell", 1);
    cfg.slope_min = declare_parameter("slope_min_deg", cfg.slope_min);
    cfg.slope_max = declare_parameter("slope_max_deg", cfg.slope_max);
    cfg.radius = declare_parameter("slope_fit_radius", cfg.radius);
    cfg.residual = declare_parameter("slope_max_residual", cfg.residual);
    cfg.rise = declare_parameter("stair_rise", cfg.rise);
    cfg.tread = declare_parameter("stair_tread", cfg.tread);
    cfg.rise_error = declare_parameter("stair_rise_tolerance", cfg.rise_error);
    cfg.half_width = declare_parameter("stair_half_width", cfg.half_width);
    cfg.min_width = declare_parameter("stair_min_width", cfg.min_width);
    cfg.min_area = declare_parameter("terrain_min_component_area", cfg.min_area);
    cfg.heights = declare_parameter("level_heights", cfg.heights);
    cfg.overrides = declare_parameter("passage_overrides", cfg.overrides);
    cfg.tolerance = declare_parameter("level_tolerance", cfg.tolerance);
    cfg.cliff = declare_parameter("cliff_height", cfg.cliff);

    if (pcd_file_.empty()) {
      throw std::runtime_error("参数 pcd_file 未设置，需要指向先验 PCD 地图");
    }
    if (resolution_ <= 0 || cfg.z_max <= cfg.z_min) {
      throw std::runtime_error("resolution 必须为正且 z_max 必须大于 z_min");
    }

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(topic_, qos);
    terrain_type_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      terrain_type_topic_, qos);
    terrain_direction_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      terrain_direction_topic_, qos);
    terrain_cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      terrain_cloud_topic_, qos);

    RCLCPP_INFO(get_logger(), "读取先验地图 %s ...", pcd_file_.c_str());
    topology_pub_ = create_publisher<terrain::Topology>("/terrain/topology", qos);
    elevation_pub_ = create_publisher<sensor_msgs::msg::Image>("/terrain/elevation", qos);
    level_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/terrain/level", qos);
    fence_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/terrain/virtual_obstacles", qos);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/terrain/markers", qos);
    build_grid(cfg);
    log_source();
    publisher_->publish(grid_);
    if (auto_terrain_) {
      terrain_type_publisher_->publish(terrain_type_grid_);
      terrain_direction_publisher_->publish(terrain_direction_grid_);
      if (!terrain_cloud_.data.empty()) {
        terrain_cloud_publisher_->publish(terrain_cloud_);
      }
    }
    RCLCPP_INFO(
      get_logger(), "栅格图 %ux%u @ %.3fm，原点 (%.2f, %.2f)，已发布到 %s",
      grid_.info.width, grid_.info.height, resolution_,
      grid_.info.origin.position.x, grid_.info.origin.position.y, topic_.c_str());
    if (auto_terrain_) {
      RCLCPP_INFO(
        get_logger(),
        "PCD 地形识别已发布: %s 和 %s（平地=%zu 障碍=%zu 坡道=%zu 台阶=%zu）",
        terrain_type_topic_.c_str(), terrain_direction_topic_.c_str(),
        terrain_counts_[0], terrain_counts_[1], terrain_counts_[2], terrain_counts_[3]);
      RCLCPP_INFO(
        get_logger(), "%s 已发布（地形彩色叠加，%zu 个格子）",
        terrain_cloud_topic_.c_str(),
        static_cast<std::size_t>(terrain_cloud_.width) *
        static_cast<std::size_t>(terrain_cloud_.height));
    }

    if (!save_prefix_.empty()) {
      save_map();
    }
  }

private:
  void log_source() const
  {
    // 把真正读到的文件信息打出来，避免"看的到底是哪张图"说不清。
    std::error_code ec;
    const auto resolved = std::filesystem::canonical(pcd_file_, ec);
    const std::string path = ec ? pcd_file_ : resolved.string();

    struct stat file_info {};
    std::string stamp = "未知";
    if (stat(path.c_str(), &file_info) == 0) {
      char buffer[32] = {0};
      std::strftime(
        buffer, sizeof(buffer), "%F %T",
        std::localtime(&file_info.st_mtime));
      stamp = buffer;
    }
    RCLCPP_INFO(get_logger(), "先验地图实际文件: %s", path.c_str());
    RCLCPP_INFO(
      get_logger(),
      "  大小 %ld 字节 | 修改时间 %s | 总点数 %zu | 表面 z∈[%.2f,%.2f] 内 %zu 点",
      static_cast<long>(file_info.st_size), stamp.c_str(), total_points_, surface_z_min_,
      surface_z_max_, band_points_);
  }

  void build_grid(const terrain::Config & cfg)
  {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_file_, cloud) != 0) {
      throw std::runtime_error("读不了 PCD 文件: " + pcd_file_);
    }
    total_points_ = cloud.size();

    // Grid::build validates the terrain parameters before classifying cells.
    if (surface_z_max_ <= surface_z_min_) {
      throw std::runtime_error("surface_z_max 必须大于 surface_z_min");
    }

    const double inf = std::numeric_limits<double>::max();
    double min_x = inf, min_y = inf, max_x = -inf, max_y = -inf;
    std::size_t kept = 0;
    for (const auto & point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z))
      {
        continue;
      }
      if (point.z < surface_z_min_ || point.z > surface_z_max_) {
        continue;
      }
      min_x = std::min(min_x, static_cast<double>(point.x));
      min_y = std::min(min_y, static_cast<double>(point.y));
      max_x = std::max(max_x, static_cast<double>(point.x));
      max_y = std::max(max_y, static_cast<double>(point.y));
      ++kept;
    }
    if (kept == 0) {
      band_points_ = 0;
      throw std::runtime_error("可通行表面高度范围内没有点，检查 surface_z_min/max");
    }
    band_points_ = kept;

    const double origin_x = std::floor(min_x / resolution_) * resolution_;
    const double origin_y = std::floor(min_y / resolution_) * resolution_;
    const double span_x = (std::floor(max_x / resolution_) + 1) * resolution_ - origin_x;
    const double span_y = (std::floor(max_y / resolution_) + 1) * resolution_ - origin_y;
    if (!(span_x * span_y / (resolution_ * resolution_) <= 10000000.)) {
      throw std::runtime_error("PCD grid too large, check resolution and outliers");
    }
    const int width = std::max(1, static_cast<int>(std::lround(span_x / resolution_)));
    const int height = std::max(1, static_cast<int>(std::lround(span_y / resolution_)));


    terrain::Grid g(width, height, resolution_, {origin_x, origin_y});
    std::vector<std::vector<float>> samples(g.surface.size());
    for (const auto & point : cloud.points) {
      int i = g.index({point.x, point.y});
      if (i >= 0 && std::isfinite(point.z)) {samples[i].push_back(point.z);}
    }
    g.build(cfg, samples, surface_z_min_, surface_z_max_);
    grid_.header.frame_id = frame_id_;
    grid_.header.stamp = now();
    grid_.info.resolution = resolution_;
    grid_.info.width = width;
    grid_.info.height = height;
    grid_.info.origin.position.x = origin_x;
    grid_.info.origin.position.y = origin_y;
    grid_.info.origin.orientation.w = 1.;
    grid_.data = g.occupancy;
    if (!mark_unknown_) {std::replace(grid_.data.begin(), grid_.data.end(), int8_t(-1), int8_t(0));}
    terrain_type_grid_ = terrain_direction_grid_ = grid_;
    terrain_type_grid_.data = g.type;
    terrain_direction_grid_.data = g.direction;
    for (int t : g.type) {++terrain_counts_[t];}
    if (!auto_terrain_) {return;}
    g.topology.header = grid_.header;
    g.topology.info = grid_.info;
    topology_pub_->publish(g.topology);
    auto layer = grid_;
    layer.data = g.level;
    level_pub_->publish(layer);
    layer.data = g.fences;
    fence_pub_->publish(layer);
    sensor_msgs::msg::Image image;
    image.header = grid_.header;
    image.width = width;
    image.height = height;
    image.encoding = "32FC1";
    image.step = width * sizeof(float);
    image.data.resize(image.step * height);
    std::memcpy(image.data.data(), g.surface.data(), image.data.size());
    elevation_pub_->publish(image);
    markers(g);
    build_terrain_cloud(g);
  }

  void markers(const terrain::Grid & g)
  {
    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray array;
    auto add = [&](int kind) -> Marker & {
        auto & m = array.markers.emplace_back();
        m.header = grid_.header;
        m.ns = "terrain";
        m.id = array.markers.size();
        m.type = kind;
        m.pose.orientation.w = 1.;
        m.color.a = 1.;
        m.color.b = .22;
        m.scale.z = .22;
        return m;
      };
    add(Marker::ARROW).action = Marker::DELETEALL;
    auto text = [&](terrain::Point p, const std::string & label) {
        auto & m = add(Marker::TEXT_VIEW_FACING);
        m.text = label;
        m.pose.position.x = p.x;
        m.pose.position.y = p.y;
        m.pose.position.z = .14;
      };
    const auto & top = g.topology;
    // Choose an interior label location even on concave platforms.
    cv::Mat1b mask(g.height, g.width);
    for (size_t i = 0; i < top.region.size(); ++i) {mask(i) = top.region[i] != 0;}
    cv::Mat1f clearance;
    cv::distanceTransform(mask, clearance, cv::DIST_L2, 3);
    std::vector<float> best(top.region_level.size());
    std::vector<terrain::Point> anchor(top.region_level.size());
    for (size_t i = 0; i < top.region.size(); ++i) {
      auto id = top.region[i];
      if (id && clearance(i) > best[id]) {
        best[id] = clearance(i);
        anchor[id] = g.center(i);
      }
    }
    for (size_t id = 1; id < anchor.size(); ++id) {
      int l = top.region_level[id];
      auto label = "L" + std::to_string(l) + "/R" + std::to_string(id) + "/" +
        std::to_string(int(std::round(top.level_heights[l] * 100))) + "cm";
      text(anchor[id], label);
    }
    for (const auto & b : top.passages) {
      auto arrow = [&](bool up) {
          auto & m = add(Marker::ARROW);
          m.scale.x = .045;
          m.scale.y = .13;
          m.scale.z = .16;
          m.points.resize(2);
          auto & lo = m.points[up ? 0 : 1];
          auto & hi = m.points[up ? 1 : 0];
          lo.x = b.lower_x; lo.y = b.lower_y; lo.z = .1;
          hi.x = b.upper_x; hi.y = b.upper_y; hi.z = .1;
        };
      if (b.allow_up) {arrow(true);}
      if (b.allow_down) {arrow(false);}
      std::string label = "L" + std::to_string(top.region_level[b.lower_region]) +
        (b.allow_up ? (b.allow_down ? "<->" : "->") : "<-") +
        "L" + std::to_string(top.region_level[b.upper_region]);
      bool vertical = std::abs(b.lower_y - b.upper_y) > std::abs(b.lower_x - b.upper_x);
      text(
        {(b.lower_x + b.upper_x) / 2 + (vertical ? .85 : 0),
          (b.lower_y + b.upper_y) / 2 + (vertical ? 0 : .24)}, label);
      RCLCPP_INFO(
        get_logger(), "%s %s (%.2f, %.2f) (%.2f, %.2f)",
        b.type == 2 ? "ramp" : "stairs", label.c_str(), b.lower_x, b.lower_y, b.upper_x, b.upper_y);
    }
    marker_pub_->publish(array);
  }

  void build_terrain_cloud(const terrain::Grid & g)
  {
    const auto & terrain = g.type;
    const auto count = std::count_if(g.occupancy.begin(), g.occupancy.end(),
      [](int8_t cost) {return cost >= 0;});
    if (!count) {return;}

    terrain_cloud_.header = grid_.header;
    terrain_cloud_.height = 1;
    terrain_cloud_.width = static_cast<uint32_t>(count);
    sensor_msgs::PointCloud2Modifier modifier(terrain_cloud_);
    modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
    modifier.resize(count);

    sensor_msgs::PointCloud2Iterator<float> iter_x(terrain_cloud_, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(terrain_cloud_, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(terrain_cloud_, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_r(terrain_cloud_, "r");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_g(terrain_cloud_, "g");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_b(terrain_cloud_, "b");
    for (std::size_t index = 0; index < terrain.size(); ++index) {
      if (g.occupancy[index] < 0) {continue;}
      const auto center = g.center(index);
      uint32_t rgb = g.fences[index] ? 0xff2020 : terrain[index] == 1 ? 0x000000 :
        terrain[index] == 2 ? 0x20ca63 : terrain[index] == 3 ? 0xff8c00 :
        g.level[index] == 2 ? 0x2863bc : g.level[index] == 1 ? 0x8dc9fa : 0xdedede;
      *iter_x = static_cast<float>(center.x);
      *iter_y = static_cast<float>(center.y);
      *iter_z = .035F;
      *iter_r = rgb >> 16;
      *iter_g = rgb >> 8;
      *iter_b = rgb;
      ++iter_x;
      ++iter_y;
      ++iter_z;
      ++iter_r;
      ++iter_g;
      ++iter_b;
    }
  }

  void save_map() const
  {
    const int width = static_cast<int>(grid_.info.width);
    const int height = static_cast<int>(grid_.info.height);

    // map_server 约定 0=占据(黑)、254=空闲(白)、205=未知(灰)；图像行序自上而下，
    // 栅格行序自下而上，所以要上下翻转。
    std::vector<uint8_t> image(static_cast<std::size_t>(width) * height, 254);
    for (int row = 0; row < height; ++row) {
      const int image_row = height - 1 - row;
      for (int col = 0; col < width; ++col) {
        const int8_t value = grid_.data[static_cast<std::size_t>(row) * width + col];
        uint8_t & pixel = image[static_cast<std::size_t>(image_row) * width + col];
        if (value == 100) {
          pixel = 0;
        } else if (value < 0) {
          pixel = 205;
        }
      }
    }

    const std::string pgm_path = save_prefix_ + ".pgm";
    std::ofstream pgm(pgm_path, std::ios::binary);
    if (!pgm) {
      RCLCPP_WARN(get_logger(), "写不了 %s", pgm_path.c_str());
      return;
    }
    pgm << "P5\n" << width << " " << height << "\n255\n";
    pgm.write(
      reinterpret_cast<const char *>(image.data()),
      static_cast<std::streamsize>(image.size()));

    const std::string yaml_path = save_prefix_ + ".yaml";
    std::ofstream yaml(yaml_path);
    if (!yaml) {
      RCLCPP_WARN(get_logger(), "写不了 %s", yaml_path.c_str());
      return;
    }
    const std::string base = pgm_path.substr(pgm_path.find_last_of('/') + 1);
    yaml << "image: " << base << "\n"
         << "resolution: " << grid_.info.resolution << "\n"
         << "origin: [" << grid_.info.origin.position.x << ", "
         << grid_.info.origin.position.y << ", 0.0]\n"
         << "negate: 0\n"
         << "occupied_thresh: 0.65\n"
         << "free_thresh: 0.196\n";

    RCLCPP_INFO(get_logger(), "已保存 %s 和 %s", pgm_path.c_str(), yaml_path.c_str());
  }

  rclcpp::Publisher<terrain::Topology>::SharedPtr topology_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr elevation_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr level_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr fence_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  std::string pcd_file_;
  double resolution_{0.03};
  bool mark_unknown_{true};
  std::string frame_id_;
  std::string topic_;
  std::string save_prefix_;
  bool auto_terrain_{true};
  std::string terrain_type_topic_;
  std::string terrain_direction_topic_;
  std::string terrain_cloud_topic_;
  double surface_z_min_{-0.30};
  double surface_z_max_{1.20};
  std::size_t total_points_{0};
  std::size_t band_points_{0};
  std::array<std::size_t, 4> terrain_counts_ {};

  nav_msgs::msg::OccupancyGrid grid_;
  nav_msgs::msg::OccupancyGrid terrain_type_grid_;
  nav_msgs::msg::OccupancyGrid terrain_direction_grid_;
  sensor_msgs::msg::PointCloud2 terrain_cloud_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr publisher_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_type_publisher_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_direction_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_cloud_publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<PcdToOccupancyMap>());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("pcd_to_occupancy_map"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
