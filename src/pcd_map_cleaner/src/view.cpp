#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/io/pcd_io.h>
#include <filesystem>
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("cleaner_view");
  auto folder = node->declare_parameter<std::string>("result", "");
  auto input = node->declare_parameter<std::string>("input", "");
  using Msg = sensor_msgs::msg::PointCloud2;
  std::vector<rclcpp::Publisher<Msg>::SharedPtr> pubs;
  for (std::string name :
       {"original", "scans_cleaned", "removed", "prior_aligned", "uncertain", "comparison"}) {
    std::string path = name == "original" ? input : folder + "/" + name + ".pcd";
    if (!std::filesystem::exists(path))
      continue;
    pcl::PCLPointCloud2 cloud;
    if (pcl::io::loadPCDFile(path, cloud) < 0 || cloud.data.empty())
      continue;
    Msg msg;
    msg.header.frame_id = "map";
    msg.width = cloud.width;
    msg.height = cloud.height;
    msg.point_step = cloud.point_step;
    msg.row_step = cloud.row_step;
    msg.is_dense = cloud.is_dense;
    msg.data.swap(cloud.data);
    for (auto &f : cloud.fields) {
      msg.fields.emplace_back();
      auto &out = msg.fields.back();
      out.name = f.name;
      out.offset = f.offset;
      out.count = f.count;
      out.datatype = f.datatype;
    }
    pubs.push_back(
        node->create_publisher<Msg>("/cleaner/" + name, rclcpp::QoS(1).transient_local()));
    pubs.back()->publish(msg);
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
}
