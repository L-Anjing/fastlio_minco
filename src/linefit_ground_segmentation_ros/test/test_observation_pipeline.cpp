// Offline tests of the existing callback; no sensor/FAST-LIO/Nav2 is started.
#define GROUND_SEGMENTATION_NO_MAIN
#include "../src/ground_segmentation_node.cc"

#include <algorithm>
#include <iostream>
#include <limits>

namespace {
void require(bool condition, const std::string &message) {
  if (!condition) throw std::runtime_error(message);
}

void checkLibraryPartitionsAndInvalidPoints() {
  for (const auto counts : {std::pair<int, int>{5, 4}, {3, 8}}) {
    GroundSegmentationParams p;
    p.n_segments = counts.first;
    p.n_threads = counts.second;
    p.n_bins = 120;
    p.sensor_height = 0.6154;
    p.min_slope = -0.4;
    p.line_search_angle = 0.0;  // Neighbors must not mask an unprocessed segment.
    PointCloud cloud;
    for (int a = 0; a < p.n_segments; ++a) {
      const double angle = -M_PI + (a + 0.5) * 2 * M_PI / p.n_segments;
      for (int r = 0; r < 17; ++r) {
        const double d = 1.0 + 0.2 * r;
        cloud.emplace_back(d * std::cos(angle), d * std::sin(angle), -p.sensor_height);
      }
    }
    GroundSegmentation segmenter(p);
    std::vector<int> labels;
    segmenter.segment(cloud, &labels);
    require(std::count(labels.begin(), labels.end(), 1) == cloud.size(),
            "segment/point thread remainders lost ground points");

    const size_t valid = cloud.size();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    cloud.emplace_back(nan, 0, 0);
    cloud.emplace_back(0, inf, 0);
    cloud.emplace_back(1, 0, nan);
    cloud.emplace_back(1, 0, -inf);
    segmenter.segment(cloud, &labels);
    require(std::count(labels.begin(), labels.end(), 1) == valid,
            "invalid points corrupted valid ground labels");
    require(std::all_of(labels.begin() + valid, labels.end(), [](int v) {return v == 0;}),
            "invalid points received ground labels");
  }

  GroundSegmentationParams p;
  p.n_segments = 3;
  p.n_threads = 8;
  p.sensor_height = 0.6154;
  p.min_slope = -0.4;
  PointCloud small;
  for (float r : {1.0f, 1.8f, 2.6f}) small.emplace_back(r, 0, -p.sensor_height);
  std::vector<int> labels;
  GroundSegmentation(p).segment(small, &labels);
  require(std::count(labels.begin(), labels.end(), 1) == 3,
          "fewer points/segments than threads were lost");

  // Demonstrate the actual label conflict, independently of the final routing.
  p.max_dist_to_line = .10;
  small.emplace_back(1.8f, 0, -p.sensor_height + .06);
  GroundSegmentation(p).segment(small, &labels);
  require(labels.back() == 1, "6cm test point did not exercise the Ground-label conflict");
}

struct CallbackFixture {
  std::shared_ptr<SegmentationNode> node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::vector<sensor_msgs::msg::PointCloud2> grounds, obstacles;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr ground_sub, obstacle_sub;
  Eigen::Affine3d body_from_lidar = Eigen::Affine3d::Identity();

  CallbackFixture(bool inverted, bool restamp, bool experiment = true) {
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    std::vector<std::string> args{"--ros-args", "--params-file", LINEFIT_PARAMS_FILE};
    if (experiment) {
      args.insert(args.end(), {"--params-file", LINEFIT_EXPERIMENT_FILE});
    }
    options.arguments(args);
    options.parameter_overrides({rclcpp::Parameter("restamp_output", restamp)});
    node = std::make_shared<SegmentationNode>(options);
    ground_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
        node->ground_pub_->get_topic_name(), rclcpp::QoS(10),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {grounds.push_back(*msg);});
    obstacle_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
        node->obstacle_pub_->get_topic_name(), rclcpp::QoS(10),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {obstacles.push_back(*msg);});
    executor.add_node(node);
    body_from_lidar.translation() = Eigen::Vector3d(-0.03911, 0, node->params_.sensor_height);
    if (inverted) body_from_lidar.linear() = Eigen::Vector3d(1, -1, -1).asDiagonal();
  }

  void setStaticTransform() {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "base_link";
    tf.child_frame_id = "livox_frame";
    tf.header.stamp.sec = 1000;
    tf.transform.translation.x = body_from_lidar.translation().x();
    tf.transform.translation.z = body_from_lidar.translation().z();
    const Eigen::Quaterniond q(body_from_lidar.linear());
    tf.transform.rotation.w = q.w(); tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y(); tf.transform.rotation.z = q.z();
    require(node->tf_buffer_->setTransform(tf, "offline_test", true), "static TF rejected");
  }

  sensor_msgs::msg::PointCloud2::SharedPtr input(int stamp = 123) {
    PointCloud cloud;
    auto add = [&](double x, double y, double z) {
      const Eigen::Vector3d lidar = body_from_lidar.inverse() * Eigen::Vector3d(x, y, z);
      cloud.emplace_back(lidar.x(), lidar.y(), lidar.z());
    };
    // Ground points with the original radial/angle bins and LiDAR origin.
    for (int a = 0; a < 360; ++a) {
      const double angle = (a + 0.5) * M_PI / 180;
      for (int r = 10; r < 80; ++r) add(r * .1 * std::cos(angle), r * .1 * std::sin(angle), 0);
    }
    // At the same radial position, LineFit can label these <10cm points Ground.
    add(2, 0, .06); add(2, .02, .20); add(2, .04, .29);
    add(2, .06, .04);  // Below the experimental band.
    add(2, .08, .31);  // Above the experimental band.
    add(.1, 0, .20);   // Inside the unchanged vehicle box.
    cloud.emplace_back(1, 0, std::numeric_limits<float>::quiet_NaN());
    auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(cloud, *msg);
    msg->header.frame_id = "livox_frame";
    msg->header.stamp.sec = stamp;
    msg->header.stamp.nanosec = 42;
    return msg;
  }

  void process(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    node->scanCallback(msg);
    executor.spin_some();
  }
};

void checkCallback(bool inverted, bool restamp) {
  CallbackFixture f(inverted, restamp);
  auto msg = f.input();
  f.process(msg);
  require(f.grounds.empty() && f.obstacles.empty(), "missing TF published an observation");
  f.setStaticTransform();
  f.process(msg);
  require(f.grounds.size() == 1 && f.obstacles.size() == 1, "valid static TF did not publish");
  require(f.grounds.back().width > 24000, "ground cloud was lost");
  require(f.obstacles.back().width == 3, "5-30cm band, ground override or body filter failed");
  require(f.grounds.back().header.frame_id == "livox_frame", "output frame was changed");
  require(f.grounds.back().header.stamp == f.obstacles.back().header.stamp, "output times differ");
  if (!restamp) require(f.grounds.back().header.stamp == msg->header.stamp, "sample time changed");
  else require(f.grounds.back().header.stamp != msg->header.stamp, "restamp was not preserved");
  PointCloud ground, obstacle;
  pcl::fromROSMsg(f.grounds.back(), ground);
  pcl::fromROSMsg(f.obstacles.back(), obstacle);
  for (const auto &point : ground) {
    const Eigen::Vector3d body = f.body_from_lidar * Eigen::Vector3d(point.x, point.y, point.z);
    require(body.z() < .05, "low obstacle was also sent to clearing");
  }
  for (const auto &point : obstacle) {
    const Eigen::Vector3d body = f.body_from_lidar * Eigen::Vector3d(point.x, point.y, point.z);
    require(body.z() > .05 && body.z() < .30, "output coordinates/heights changed");
  }
  f.process(f.input(2000000000));  // Static TF also works far after its publication stamp.
  require(f.grounds.size() == 2, "static TF incorrectly depends on timestamp proximity");
  msg->header.frame_id = "missing_lidar_frame";
  f.process(msg);
  require(f.grounds.size() == 2 && f.obstacles.size() == 2,
          "TF failure published empty or fallback observations");
}
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    checkLibraryPartitionsAndInvalidPoints();
    for (bool inverted : {false, true}) for (bool restamp : {false, true}) {
      checkCallback(inverted, restamp);
    }
    {
      CallbackFixture production(true, true, false);
      require(production.node->obstacle_min_height_ == .15 &&
              production.node->obstacle_max_height_ == 1.5,
              "offline height overlay leaked into production parameters");
    }
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("gravity_aligned_frame", "base_link_hf")});
    bool rejected = false;
    try {auto invalid = std::make_shared<SegmentationNode>(options);}
    catch (const std::invalid_argument &) {rejected = true;}
    require(rejected, "high-frequency frame accepted as installation frame");
    std::cout << "PASS: partitions, invalid points, static TF, upright/inverted clouds, "
                 "low obstacles, filtering, original coordinates, timestamps and TF failure\n";
  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
