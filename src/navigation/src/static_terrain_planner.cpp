#include "terrain_minco_planner.hpp"

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

// Offline front end. Reuse the plugin and its snapshot/validation code with
// the prior as the only cost source. No navigator, TF or robot is required.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("static_terrain_planner");
  navigation::TerrainMincoPlanner planner;
  planner.configureStatic(node);
  using Pose = geometry_msgs::msg::PoseStamped;
  using Initial = geometry_msgs::msg::PoseWithCovarianceStamped;
  using Path = nav_msgs::msg::Path;
  Pose start;
  start.header.frame_id = "map";
  start.pose.orientation.w = 1.;
  start.pose.position.x = node->declare_parameter("start_x", 0.);
  start.pose.position.y = node->declare_parameter("start_y", 0.);
  auto publisher = node->create_publisher<Path>("/plan", rclcpp::QoS(1).transient_local());
  publisher->on_activate();
  auto initial = node->create_subscription<Initial>(
    "/initialpose", 10,
    [&](Initial::ConstSharedPtr msg) {
      start.header = msg->header;
      start.pose = msg->pose.pose;
    });
  Pose::ConstSharedPtr pending;
  std::chrono::steady_clock::time_point deadline;
  auto goal = node->create_subscription<Pose>(
    "/goal_pose", 10,
    [&](Pose::ConstSharedPtr msg) {
      pending = msg;
      deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    });
  auto timer = node->create_wall_timer(
    std::chrono::milliseconds(50),
    [&]() {
      if (!pending || (!planner.staticInputsReady() && std::chrono::steady_clock::now() < deadline)) {
        return;
      }
      auto msg = std::move(pending);
      try {
        publisher->publish(planner.createPlan(start, *msg));
      } catch (const std::exception & e) {
        RCLCPP_WARN(node->get_logger(), "%s", e.what());
        Path empty;
        empty.header = msg->header;
        publisher->publish(empty);
      }
    });
  rclcpp::spin(node->get_node_base_interface());
  planner.cleanup();
  rclcpp::shutdown();
  return 0;
}
