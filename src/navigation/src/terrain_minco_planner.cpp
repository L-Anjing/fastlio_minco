#include "terrain_minco_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_util/node_utils.hpp>
#include <opencv2/imgproc.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <navigation/terrain_core/path_planner/search/grid_utils.hpp>
#include <navigation/footprint_collision.hpp>

namespace navigation
{
namespace
{

template<typename T>
T parameter(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & name, const std::string & key, const T & default_value)
{
  const std::string full_name = name + "." + key;
  nav2_util::declare_parameter_if_not_declared(
    node, full_name, rclcpp::ParameterValue(default_value));
  T value{};
  node->get_parameter(full_name, value);
  return value;
}

bool identityOrientation(const geometry_msgs::msg::Quaternion & q)
{
  return std::abs(q.x) < 1.0e-6 && std::abs(q.y) < 1.0e-6 &&
         std::abs(q.z) < 1.0e-6 && std::abs(std::abs(q.w) - 1.0) < 1.0e-6;
}

double poseYaw(const geometry_msgs::msg::Quaternion & q)
{
  // Heading of the projected body X axis, including roll/pitch on slopes.
  const double x = q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z;
  const double y = 2. * (q.w * q.z + q.x * q.y);
  if (!std::isfinite(x) || !std::isfinite(y) || std::hypot(x, y) < 1e-9) {
    throw nav2_core::PlannerException("Invalid pose orientation");
  }
  return std::atan2(y, x);
}

double pointDistanceSquared(const geometry_msgs::msg::PoseStamped & pose, const Eigen::Vector2d & p)
{
  const double dx = pose.pose.position.x - p.x();
  const double dy = pose.pose.position.y - p.y();
  return dx * dx + dy * dy;
}

geometry_msgs::msg::Quaternion yawQuaternion(const double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

}  // namespace

void TerrainMincoPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer>,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  name_ = std::move(name);
  costmap_ros_ = std::move(costmap_ros);
  if (costmap_ros_) {
    costmap_ = costmap_ros_->getCostmap();
    global_frame_ = costmap_ros_->getGlobalFrameID();
  }
  const auto node = node_.lock();
  if (!node || (costmap_ros_ && !costmap_)) {
    throw nav2_core::PlannerException("TerrainMincoPlanner configure failed");
  }

  occupied_cost_threshold_ = parameter(node, name_, "occupied_cost_threshold", 253);
  unknown_traversal_cost_ = parameter(node, name_, "unknown_traversal_cost", 50);
  max_astar_expansions_ = parameter(node, name_, "max_astar_expansions", 1000000);
  minco_max_iterations_ = parameter(node, name_, "minco_max_iterations", 400);
  aligned_landing_radius_ = parameter(node, name_, "aligned_landing_radius", costmap_ ? 0.0 : 1.42);
  std::vector<geometry_msgs::msg::Point> footprint;
  if (costmap_ros_) {
    footprint = costmap_ros_->getRobotFootprint();
  } else {
    const auto spec = parameter(node, name_, "footprint", std::string{});
    if (!nav2_costmap_2d::makeFootprintFromString(spec, footprint)) {
      throw nav2_core::PlannerException("Missing or invalid static footprint");
    }
  }
  // Enclose the entire costmap polygon, including padding, about base_link.
  terrain_half_length_ = terrain_half_width_ = 0.;
  for (const auto & corner : footprint) {
    if (!std::isfinite(corner.x) || !std::isfinite(corner.y)) {
      throw nav2_core::PlannerException("Invalid footprint vertex");
    }
    terrain_half_length_ = std::max(terrain_half_length_, std::abs(corner.x));
    terrain_half_width_ = std::max(terrain_half_width_, std::abs(corner.y));
  }
  flat_clearance_radius_ = parameter(
    node, name_, "flat_clearance_radius", std::hypot(terrain_half_length_, terrain_half_width_));
  obstacle_weight_ = parameter(node, name_, "obstacle_weight", 1.0);
  min_terrain_alignment_cosine_ = parameter(
    node, name_, "min_terrain_alignment_cosine", 0.9659258263);
  seed_spacing_ = parameter(node, name_, "seed_spacing", 0.45);
  output_spacing_ = parameter(node, name_, "output_spacing", 0.05);
  validation_spacing_ = parameter(node, name_, "validation_spacing", 0.025);
  max_path_deviation_ = parameter(node, name_, "max_path_deviation", 0.35);
  goal_cache_tolerance_ = parameter(node, name_, "goal_cache_tolerance", 0.05);
  curvature_max_ = parameter(node, name_, "curvature_max", 4.0);
  curvature_rate_max_ = parameter(node, name_, "curvature_rate_max", 8.0);
  minco_obstacle_weight_ = parameter(node, name_, "minco_obstacle_weight", 3000.0);
  minco_curvature_weight_ = parameter(node, name_, "minco_curvature_weight", 300.0);
  minco_curvature_rate_weight_ = parameter(
    node, name_, "minco_curvature_rate_weight", 500.0);
  minco_alignment_weight_ = parameter(node, name_, "minco_alignment_weight", 1500.0);
  optimization_check_frequency_ = parameter(
    node, name_, "optimization_check_frequency", 1.0);
  costmap_stable_time_ = parameter(node, name_, "costmap_stable_time", 0.8);
  optimization_cooldown_ = parameter(node, name_, "optimization_cooldown", 1.5);
  minimum_length_improvement_ratio_ = parameter(
    node, name_, "minimum_length_improvement_ratio", 0.08);
  const std::string terrain_type_topic = parameter(
    node, name_, "terrain_type_topic", std::string("/terrain/type"));
  const std::string terrain_direction_topic = parameter(
    node, name_, "terrain_direction_topic", std::string("/terrain/direction"));

  if (occupied_cost_threshold_ <= 0 || occupied_cost_threshold_ > 255 ||
    seed_spacing_ <= 0.0 || output_spacing_ <= 0.0 || validation_spacing_ <= 0.0 ||
    curvature_max_ <= 0.0 || curvature_rate_max_ <= 0.0 ||
    !(aligned_landing_radius_ >= 0 && aligned_landing_radius_ <= 10) ||
    !std::isfinite(flat_clearance_radius_) || flat_clearance_radius_ <= 0.0 ||
    terrain_half_length_ <= 0.0 ||
    terrain_half_width_ <= 0.0 ||
    optimization_check_frequency_ <= 0.0 || costmap_stable_time_ < 0.0 ||
    optimization_cooldown_ < 0.0 || minimum_length_improvement_ratio_ < 0.0 ||
    minimum_length_improvement_ratio_ >= 1.0 ||
    min_terrain_alignment_cosine_ <= 0.0 || min_terrain_alignment_cosine_ > 1.0)
  {
    throw nav2_core::PlannerException("TerrainMincoPlanner parameters are invalid");
  }

  const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  topology_sub_ = node->create_subscription<Graph>(
    "/terrain/topology", qos,
    [this](Graph::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(terrain_mutex_);
      topology_ = msg;
    });
  using Grid = nav_msgs::msg::OccupancyGrid;
  auto subscribe_grid = [&](const std::string & topic, Grid::SharedPtr & layer) {
      return node->create_subscription<Grid>(topic, qos, [this, &layer](Grid::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(terrain_mutex_);
          layer = std::move(msg);
        });
    };
  map_sub_ = subscribe_grid("/map", prior_);
  terrain_type_sub_ = subscribe_grid(terrain_type_topic, terrain_type_);
  terrain_direction_sub_ = subscribe_grid(terrain_direction_topic, terrain_direction_);
  plan_meta_pub_ = node->create_publisher<navigation::msg::PlanMeta>(
    "/terrain_minco/plan_meta", rclcpp::QoS(10).reliable());

  RCLCPP_INFO(
    node->get_logger(),
    "Configured %s: semantic A* + quintic MINCO, flat clearance %.3f m, terrain topics [%s, %s]",
    name_.c_str(), flat_clearance_radius_, terrain_type_topic.c_str(),
    terrain_direction_topic.c_str());
}

bool TerrainMincoPlanner::staticInputsReady() const
{
  std::lock_guard<std::mutex> lock(terrain_mutex_);
  return topology_ && prior_ && terrain_type_ && terrain_direction_ &&
         topology_->header == prior_->header && topology_->header == terrain_type_->header &&
         topology_->header == terrain_direction_->header;
}

void TerrainMincoPlanner::configureStatic(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
{
  configure(node, "TerrainMinco", nullptr, nullptr);
}

void TerrainMincoPlanner::cleanup()
{
  map_sub_.reset();
  topology_sub_.reset();
  topology_.reset();
  prior_.reset();
  cached_topology_.reset();
  map_cache_ = {};
  terrain_type_sub_.reset();
  terrain_direction_sub_.reset();
  plan_meta_pub_.reset();
  costmap_ = nullptr;
  costmap_ros_.reset();
  cached_path_.poses.clear();
  cached_path_s_.clear();
  have_cached_path_ = false;
  have_lethal_source_count_ = false;
  optimization_pending_ = false;
}

void TerrainMincoPlanner::activate()
{
  if (const auto node = node_.lock()) {
    RCLCPP_INFO(node->get_logger(), "Activating %s", name_.c_str());
  }
}

void TerrainMincoPlanner::deactivate()
{
  if (const auto node = node_.lock()) {
    RCLCPP_INFO(node->get_logger(), "Deactivating %s", name_.c_str());
  }
}

TerrainMincoPlanner::PlanningSnapshot TerrainMincoPlanner::makeSnapshot()
{
  Graph::ConstSharedPtr topo;
  nav_msgs::msg::OccupancyGrid::SharedPtr terrain_type, terrain_direction, prior;
  {
    std::lock_guard<std::mutex> lock(terrain_mutex_);
    terrain_type = terrain_type_;
    terrain_direction = terrain_direction_;
    topo = topology_;
    prior = prior_;
  }
  auto matches = [&](const auto & grid) {
      return grid && grid->header == topo->header && grid->info == topo->info &&
             grid->data.size() == size_t(topo->info.width) * topo->info.height;
    };
  if (!topo || topo->header.frame_id != global_frame_ ||
    !identityOrientation(topo->info.origin.orientation) || !matches(terrain_type) ||
    !matches(terrain_direction) || !matches(prior))
  {
    throw nav2_core::PlannerException("waiting for matching /map and terrain topology");
  }
  unsigned int width = prior->info.width, height = prior->info.height;
  double resolution = prior->info.resolution;
  double origin_x = prior->info.origin.position.x, origin_y = prior->info.origin.position.y;
  std::vector<uint8_t> costs;
  if (costmap_) {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    width = costmap_->getSizeInCellsX();
    height = costmap_->getSizeInCellsY();
    resolution = costmap_->getResolution();
    origin_x = costmap_->getOriginX();
    origin_y = costmap_->getOriginY();
    const unsigned char * source = costmap_->getCharMap();
    costs.assign(source, source + static_cast<size_t>(width) * height);
  }

  terrain_core::GridGeometry geometry(
    static_cast<int>(width), static_cast<int>(height), resolution,
    Eigen::Vector2d(origin_x, origin_y));
  // A stationary robot may receive repeated requests on identical data. Compare
  // all source layers, rolling origin and current cost bytes before reusing any mask.
  const auto & last = map_cache_.snapshot;
  if (last.cost && last.terrain.topology->graph == topo && map_cache_.prior == prior &&
    map_cache_.type == terrain_type && map_cache_.direction == terrain_direction &&
    last.cost->geometry.same_geometry(geometry) && map_cache_.input_costs == costs)
  {
    return last;
  }
  MapCache next{prior, terrain_type, terrain_direction, costs, {}};
  if (!costmap_) {costs.resize(prior->data.size());}
  std::shared_ptr<terrain_core::TopologyRules> rules;
  try {
    rules = std::make_shared<terrain_core::TopologyRules>(topo, geometry);
  } catch (const std::invalid_argument & e) {
    throw nav2_core::PlannerException(e.what());
  }
  std::vector<Eigen::Vector2d> directions(costs.size(), Eigen::Vector2d::Zero());
  std::vector<uint8_t> terrain_labels(costs.size(), 0);
  // All three prior layers share the validated topology geometry.
  const terrain_core::GridGeometry source(topo->info);
  for (unsigned int y = 0; y < height; ++y) {
    for (unsigned int x = 0; x < width; ++x) {
      const size_t index = static_cast<size_t>(y) * width + x;
      const auto cell = source.containing_cell(geometry.cell_center(Eigen::Vector2i(x, y)));
      if (!cell || (!rules->region[index] && !rules->passage[index])) {
        costs[index] = nav2_costmap_2d::LETHAL_OBSTACLE;
        continue;
      }
      const size_t j = static_cast<size_t>(cell->y()) * topo->info.width + cell->x();
      const int raw_label = terrain_type->data[j];
      if (prior->data[j] != 0 || raw_label < 0) {
        costs[index] = nav2_costmap_2d::LETHAL_OBSTACLE;
        continue;
      }
      if (costs[index] == nav2_costmap_2d::NO_INFORMATION) {
        costs[index] = static_cast<uint8_t>(std::clamp(unknown_traversal_cost_, 0, 252));
      } else if (costs[index] != nav2_costmap_2d::LETHAL_OBSTACLE) {
        costs[index] = std::min<uint8_t>(costs[index], 252);
      }
      const int label = raw_label <= 3 ? raw_label :
        static_cast<int>(terrain_core::TerrainType::OBSTACLE);
      const auto id = rules->passage[index];
      if ((id && topo->passages[id - 1].type != label) || (!id && label >= 2)) {
        throw nav2_core::PlannerException("inconsistent terrain type and passage id");
      }
      terrain_labels[index] = static_cast<uint8_t>(label);
      if (label == static_cast<int>(terrain_core::TerrainType::OBSTACLE)) {
        costs[index] = nav2_costmap_2d::LETHAL_OBSTACLE;
        continue;
      }
      if (label < static_cast<int>(terrain_core::TerrainType::SLOPE)) {
        continue;
      }
      const int encoded_direction = terrain_direction->data[j];
      if (encoded_direction < 0 || encoded_direction > 100) {
        // A directional terrain without a direction is unsafe, so make it impassable.
        costs[index] = nav2_costmap_2d::LETHAL_OBSTACLE;
        continue;
      }
      const double angle = 2.0 * std::numbers::pi *
        static_cast<double>(encoded_direction) / 100.0;
      directions[index] = Eigen::Vector2d(std::cos(angle), std::sin(angle));
    }
  }

  // The grid is a search filter. Check the physical footprint again on output.
  // Terrain obstacles and unknown prior cells have already been marked lethal.
  // Freeze the mask before applying the footprint to avoid double inflation.
  const cv::Mat1b raw_costs(height, width, costs.data());
  const cv::Mat1b free_mask = raw_costs != nav2_costmap_2d::LETHAL_OBSTACLE;
  const size_t lethal_source_count = costs.size() - cv::countNonZero(free_mask);
  cv::Mat1f distance_cells;
  if (lethal_source_count) {
    cv::distanceTransform(free_mask, distance_cells, cv::DIST_L2, cv::DIST_MASK_PRECISE);
  }

  // Keep the rectangle aligned through the narrow landings, including the
  // flat cells where the back of the footprint is still over a passage.
  const double landing = aligned_landing_radius_;
  std::vector<Eigen::Vector2d> landing_axes;
  if (landing > 0) {landing_axes = directions;}
  const auto & footprint_axes = landing > 0 ? landing_axes : directions;
  const int landing_cells = std::ceil(landing / resolution);
  for (const auto & b : topo->passages) {
    Eigen::Vector2d lo(b.lower_x, b.lower_y), hi(b.upper_x, b.upper_y);
    Eigen::Vector2d u = (hi - lo).normalized();
    for (auto gate : {lo, hi}) {
      auto c = geometry.containing_cell(gate);
      if (!c) {continue;}
      for (int y = -landing_cells; y <= landing_cells; ++y) {
        for (int x = -landing_cells; x <= landing_cells; ++x) {
          Eigen::Vector2i q = *c + Eigen::Vector2i(x, y);
          if (!geometry.contains_cell(q)) {continue;}
          auto i = rules->index(q);
          if (landing > 0 && rules->region[i] == (gate == lo ? b.lower_region : b.upper_region) &&
            (geometry.cell_center(q) - gate).norm() <= landing && footprint_axes[i].norm() < .1)
          {
            landing_axes[i] = u;
          }
        }
      }
    }
  }
  const FootprintCollision footprint(
    free_mask, geometry.origin(), resolution, terrain_half_length_, terrain_half_width_);
  for (unsigned int y = 0; y < height; ++y) {
    for (unsigned int x = 0; x < width; ++x) {
      const size_t index = static_cast<size_t>(y) * width + x;
      const auto & axis = footprint_axes[index];
      if (axis.squaredNorm() <= .01) {
        if (lethal_source_count && distance_cells(y, x) * resolution <= flat_clearance_radius_) {
          costs[index] = nav2_costmap_2d::LETHAL_OBSTACLE;
        }
      } else if (!footprint.clear(
          geometry.cell_center(Eigen::Vector2i(x, y)), std::atan2(axis.y(), axis.x())))
      {
        costs[index] = nav2_costmap_2d::LETHAL_OBSTACLE;
      }
    }
  }

  auto & snapshot = next.snapshot;
  snapshot.free_mask = free_mask;
  if (!landing_axes.empty()) {
    snapshot.landing_axes = std::make_shared<std::vector<Eigen::Vector2d>>(std::move(landing_axes));
  }
  snapshot.terrain.topology = rules;
  snapshot.cost = std::make_shared<terrain_core::CostMap>(geometry, std::move(costs));
  snapshot.direction = std::make_shared<terrain_core::DirectionMap>(
    geometry, std::move(directions), std::move(terrain_labels));
  snapshot.lethal_source_count = lethal_source_count;

  for (uint8_t label = static_cast<uint8_t>(terrain_core::TerrainType::SLOPE);
    label <= static_cast<uint8_t>(terrain_core::TerrainType::STEP); ++label)
  {
    terrain_core::TraversalMode mode;
    mode.name = "geometric";
    mode.velocity_window = {0.0, 100.0};
    mode.run_up = label == static_cast<uint8_t>(terrain_core::TerrainType::SLOPE) ? 0.2 : 0.5;
    snapshot.terrain.selected_modes[label - 2].up = mode;
    snapshot.terrain.selected_modes[label - 2].down = mode;
    snapshot.terrain.rules[label] = {true, true};
  }
  map_cache_ = std::move(next);
  return map_cache_.snapshot;
}

bool TerrainMincoPlanner::lineOfSight(
  const Eigen::Vector2d & from, const Eigen::Vector2d & to,
  const PlanningSnapshot & snapshot) const
{
  return snapshot.terrain.topology->segment(
    *snapshot.cost, from, to,
    occupied_cost_threshold_, min_terrain_alignment_cosine_);
}

bool TerrainMincoPlanner::pathClear(
  const nav_msgs::msg::Path & path, double start_yaw, const PlanningSnapshot & snapshot) const
{
  if (path.poses.empty()) {return false;}
  const auto & topo = *snapshot.terrain.topology;
  const auto & geo = topo.geometry;
  const FootprintCollision footprint(
    snapshot.free_mask, geo.origin(), geo.resolution(), terrain_half_length_, terrain_half_width_);
  const auto & first = path.poses.front().pose.position;
  Eigen::Vector2d previous(first.x, first.y);
  double yaw = start_yaw;
  for (const auto & pose : path.poses) {
    const Eigen::Vector2d point(pose.pose.position.x, pose.pose.position.y);
    const auto cell = geo.containing_cell(point);
    if (!cell || !lineOfSight(previous, point, snapshot)) {return false;}
    double next = poseYaw(pose.pose.orientation);
    const auto index = topo.index(*cell);
    if (snapshot.landing_axes && (*snapshot.landing_axes)[index].squaredNorm() > .01) {
      const auto & axis = (*snapshot.landing_axes)[index];
      // The static demo permits lateral motion with a fixed body axis.
      // With alignment off, check the published headings even on passages.
      const double period = std::abs(terrain_half_width_ - terrain_half_length_) < 1e-9 ?
        std::numbers::pi / 2. : std::numbers::pi;
      next = yaw + std::remainder(std::atan2(axis.y(), axis.x()) - yaw, period);
    }
    if (!footprint.sweep(previous, yaw, point, next)) {
      if (const auto node = node_.lock()) {
        RCLCPP_WARN(node->get_logger(), "Footprint blocked near (%.3f, %.3f), yaw %.3f -> %.3f",
          point.x(), point.y(), yaw, next);
      }
      return false;
    }
    previous = point;
    yaw = next;
  }
  return footprint.sweep(previous, yaw, previous, poseYaw(path.poses.back().pose.orientation));
}

bool TerrainMincoPlanner::cachedPathSafe(
  const Eigen::Vector2d & start, const Eigen::Vector2d & goal,
  const PlanningSnapshot & snapshot, size_t & nearest_index,
  size_t & join_index, std::string & invalid_reason) const
{
  if (snapshot.terrain.topology->graph != cached_topology_ || !have_cached_path_ ||
    cached_path_.poses.size() < 2)
  {
    invalid_reason = "no_cached_path";
    return false;
  }
  if ((goal - cached_goal_).norm() > goal_cache_tolerance_) {
    invalid_reason = "goal_changed";
    return false;
  }
  nearest_index = 0;
  double nearest_sq = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < cached_path_.poses.size(); ++i) {
    const double d2 = pointDistanceSquared(cached_path_.poses[i], start);
    if (d2 < nearest_sq) {
      nearest_sq = d2;
      nearest_index = i;
    }
  }
  if (std::sqrt(nearest_sq) > max_path_deviation_) {
    invalid_reason = "robot_deviated";
    return false;
  }
  const auto & topo = *snapshot.terrain.topology;
  const auto start_cell = topo.geometry.containing_cell(start);
  if (!start_cell) {return false;}
  const auto passage = topo.passage[topo.index(*start_cell)];
  // A one-cell rejoin can exceed the passage angle after small lateral drift.
  // Look ahead only within this same passage. The entire join is checked.
  const double sine = std::sqrt(std::max(0., 1. - std::pow(min_terrain_alignment_cosine_, 2)));
  const double lookahead = std::sqrt(nearest_sq) / std::max(.01, sine) + 2. * output_spacing_;
  const size_t first = std::min(nearest_index + 1, cached_path_.poses.size() - 1);
  for (size_t j = first; j < cached_path_.poses.size(); ++j) {
    const auto & p = cached_path_.poses[j].pose.position;
    const Eigen::Vector2d join(p.x, p.y);
    if (j > first) {
      const auto c = topo.geometry.containing_cell(join);
      if (!passage || !c || topo.passage[topo.index(*c)] != passage ||
        cached_path_s_[j] - cached_path_s_[first] > lookahead) {break;}
    }
    if (lineOfSight(start, join, snapshot)) {
      join_index = j;
      return true;
    }
  }
  invalid_reason = "cache_join_blocked";
  return false;
}

std::vector<Eigen::Vector2d> TerrainMincoPlanner::simplifyRoute(
  const terrain_core::SpatialRoute & route,
  const Eigen::Vector2d & start, const Eigen::Vector2d & goal,
  const PlanningSnapshot & snapshot) const
{
  std::vector<Eigen::Vector2d> raw;
  raw.reserve(route.raw_path.size());
  for (const auto & cell : route.raw_path) {
    raw.push_back(snapshot.cost->geometry.cell_center(cell));
  }
  raw.front() = start;
  raw.back() = goal;

  std::vector<Eigen::Vector2d> anchors{raw.front()};
  size_t current = 0;
  while (current + 1 < raw.size()) {
    size_t next = current + 1;
    // Each non-neighbour jump is a validated gate-to-gate traversal.
    // Shortcuts must not remove either end of that edge.
    if ((route.raw_path[next] - route.raw_path[current]).squaredNorm() <= 2) {
      while (next + 1 < raw.size() &&
        (route.raw_path[next + 1] - route.raw_path[next]).squaredNorm() <= 2)
      {
        ++next;
      }
    }
    while (next > current + 1 && !lineOfSight(raw[current], raw[next], snapshot)) {
      --next;
    }
    anchors.push_back(raw[next]);
    current = next;
  }

  std::vector<Eigen::Vector2d> seeded{anchors.front()};
  for (size_t i = 0; i + 1 < anchors.size(); ++i) {
    const double distance = (anchors[i + 1] - anchors[i]).norm();
    const int pieces = std::max(1, static_cast<int>(std::ceil(distance / seed_spacing_)));
    for (int k = 1; k <= pieces; ++k) {
      seeded.push_back(
        anchors[i] +
        (static_cast<double>(k) / pieces) * (anchors[i + 1] - anchors[i]));
    }
  }
  return seeded;
}

std::vector<terrain_core::GeometricBoundary> TerrainMincoPlanner::makeMincoSeed(
  const std::vector<Eigen::Vector2d> & anchors,
  const terrain_core::DirectionMap & direction) const
{
  std::vector<terrain_core::GeometricBoundary> boundaries(anchors.size());
  for (size_t i = 0; i < anchors.size(); ++i) {
    Eigen::Vector2d tangent;
    if (i == 0) {
      tangent = anchors[1] - anchors[0];
    } else if (i + 1 == anchors.size()) {
      tangent = anchors[i] - anchors[i - 1];
    } else {
      tangent = anchors[i + 1] - anchors[i - 1];
    }
    if (tangent.norm() <= 1.0e-9) {
      tangent = Eigen::Vector2d::UnitX();
    }
    tangent.normalize();
    if (const auto terrain_direction = direction.sample_map(anchors[i]);
      terrain_direction && terrain_direction->value.norm() > 0.1)
    {
      Eigen::Vector2d aligned = terrain_direction->value.normalized();
      if (aligned.dot(tangent) < 0.0) {
        aligned = -aligned;
      }
      tangent = aligned;
    }
    boundaries[i] = {anchors[i], tangent, 0.0};
  }
  return boundaries;
}

bool TerrainMincoPlanner::validateTrajectory(
  const terrain_core::MincoTrajectory & trajectory,
  const PlanningSnapshot & snapshot, std::string & reason) const
{
  if (trajectory.empty() || !std::isfinite(trajectory.total_arc_length()) ||
    trajectory.total_arc_length() <= 0.0)
  {
    reason = "empty or non-finite trajectory";
    return false;
  }
  const int intervals = std::max(
    1, static_cast<int>(std::ceil(
      trajectory.total_arc_length() / validation_spacing_)));
  Eigen::Vector2d previous;
  for (int i = 0; i <= intervals; ++i) {
    const double s = trajectory.total_arc_length() * i / intervals;
    const auto sample = trajectory.eval_arc_length(s);
    if (!sample.p.allFinite() || !std::isfinite(sample.kappa) ||
      !std::isfinite(sample.kappa_rate))
    {
      reason = "trajectory contains a non-finite sample";
      return false;
    }

    if (i && !lineOfSight(previous, sample.p, snapshot)) {
      reason = "trajectory leaves its corridor or violates a directed gate";
      return false;
    }
    previous = sample.p;
    const auto cost = snapshot.cost->sample_map(sample.p);
    if (!cost || cost->value >= occupied_cost_threshold_) {
      reason = "trajectory intersects an occupied cell";
      return false;
    }
    if (std::abs(sample.kappa) > curvature_max_ * 1.02 ||
      std::abs(sample.kappa_rate) > curvature_rate_max_ * 1.02)
    {
      reason = "trajectory exceeds geometric limits at xy=(" +
        std::to_string(sample.p.x()) + ", " + std::to_string(sample.p.y()) +
        "), curvature=" + std::to_string(sample.kappa) +
        ", curvature_rate=" + std::to_string(sample.kappa_rate);
      return false;
    }
    const auto cell = snapshot.direction->geometry.containing_cell(sample.p);
    if (!cell || !snapshot.direction->is_terrain_body_cell(*cell)) {
      continue;
    }
    const Eigen::Vector2d terrain = snapshot.direction->raw_direction_at_cell(*cell);
    const Eigen::Vector2d heading(std::cos(sample.theta), std::sin(sample.theta));
    if (terrain.norm() <= 1.0e-9 ||
      std::abs(heading.dot(terrain.normalized())) < min_terrain_alignment_cosine_)
    {
      reason = "trajectory crosses directional terrain sideways";
      return false;
    }
    const bool going_up = heading.dot(terrain.normalized()) >= 0.0;
    if (!snapshot.terrain.selected_mode(
        snapshot.direction->terrain_label_at_cell(*cell), going_up))
    {
      reason = "trajectory uses a prohibited terrain direction";
      return false;
    }
  }
  return true;
}

nav_msgs::msg::Path TerrainMincoPlanner::trajectoryToPath(
  const terrain_core::MincoTrajectory & trajectory,
  const std_msgs::msg::Header & header,
  const geometry_msgs::msg::Quaternion & goal_orientation) const
{
  nav_msgs::msg::Path path;
  path.header = header;
  const int intervals = std::max(
    1, static_cast<int>(std::ceil(
      trajectory.total_arc_length() / output_spacing_)));
  path.poses.reserve(static_cast<size_t>(intervals) + 1);
  for (int i = 0; i <= intervals; ++i) {
    const auto sample = trajectory.eval_arc_length(
      trajectory.total_arc_length() * i / intervals);
    geometry_msgs::msg::PoseStamped pose;
    pose.header = header;
    pose.pose.position.x = sample.p.x();
    pose.pose.position.y = sample.p.y();
    pose.pose.orientation = yawQuaternion(sample.theta);
    path.poses.push_back(std::move(pose));
  }
  // Pose headings describe the geometric tangent except at the goal, where the
  // caller's requested final orientation is part of the NavigateToPose contract.
  path.poses.back().pose.orientation = goal_orientation;
  return path;
}

nav_msgs::msg::Path TerrainMincoPlanner::trimmedCachedPath(
  const geometry_msgs::msg::PoseStamped & start, const size_t next) const
{
  nav_msgs::msg::Path result;
  result.header = cached_path_.header;
  if (const auto node = node_.lock()) {
    result.header.stamp = node->now();
  }
  geometry_msgs::msg::PoseStamped first = start;
  first.header = result.header;
  const double dx = cached_path_.poses[next].pose.position.x - first.pose.position.x;
  const double dy = cached_path_.poses[next].pose.position.y - first.pose.position.y;
  if (std::hypot(dx, dy) > 1.0e-6) {
    first.pose.orientation = yawQuaternion(std::atan2(dy, dx));
  }
  result.poses.push_back(first);
  const int steps = static_cast<int>(std::ceil(std::hypot(dx, dy) / output_spacing_ - 1e-6));
  for (int k = 1; k < steps; ++k) {
    auto pose = first;
    pose.pose.position.x += dx * k / steps;
    pose.pose.position.y += dy * k / steps;
    result.poses.push_back(std::move(pose));
  }
  for (size_t i = next; i < cached_path_.poses.size(); ++i) {
    auto pose = cached_path_.poses[i];
    pose.header = result.header;
    result.poses.push_back(std::move(pose));
  }
  return result;
}

void TerrainMincoPlanner::publishPlanMeta(
  const std_msgs::msg::Header & header, const bool replanned,
  const float path_start_s, const std::string & reason, uint8_t status)
{
  if (!plan_meta_pub_) {
    return;
  }
  navigation::msg::PlanMeta meta;
  meta.header = header;
  meta.path_id = path_id_;
  meta.publish_seq = ++publish_seq_;
  meta.replanned = replanned;
  meta.path_start_s = path_start_s;
  meta.reason = reason;
  meta.status = status;
  plan_meta_pub_->publish(meta);
}

nav_msgs::msg::Path TerrainMincoPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  try {
    return plan(start, goal);
  } catch (const std::exception & error) {
    have_cached_path_ = false;
    optimization_pending_ = false;
    if (const auto node = node_.lock()) {
      std_msgs::msg::Header header;
      header.frame_id = global_frame_;
      header.stamp = node->now();
      publishPlanMeta(header, false, 0.F, error.what(), navigation::msg::PlanMeta::BLOCKED);
    }
    throw;
  }
}

nav_msgs::msg::Path TerrainMincoPlanner::plan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  const auto planning_started = std::chrono::steady_clock::now();
  const auto node = node_.lock();
  if (!node) {
    throw nav2_core::PlannerException("planner node expired");
  }
  if (start.header.frame_id != global_frame_ ||
    goal.header.frame_id != global_frame_)
  {
    throw nav2_core::PlannerException("start and goal must be in the global costmap frame");
  }

  const Eigen::Vector2d start_xy(start.pose.position.x, start.pose.position.y);
  const Eigen::Vector2d goal_xy(goal.pose.position.x, goal.pose.position.y);
  const PlanningSnapshot snapshot = makeSnapshot();

  const auto start_cell = snapshot.cost->geometry.containing_cell(start_xy);
  const auto goal_cell = snapshot.cost->geometry.containing_cell(goal_xy);
  if (!start_cell || !goal_cell) {
    throw nav2_core::PlannerException("start or goal is outside the rolling global costmap");
  }
  const auto endpoint_error = [&](const char * name, const Eigen::Vector2d & point,
      const Eigen::Vector2i & cell) -> std::string {
      const int cost = static_cast<int>(snapshot.cost->raw_cost_at_cell(cell));
      const int terrain = static_cast<int>(snapshot.direction->terrain_label_at_cell(cell));
      return std::string(name) + " is blocked by the planner footprint clearance: xy=(" +
             std::to_string(point.x()) + ", " + std::to_string(point.y()) +
             "), cell=(" + std::to_string(cell.x()) + ", " +
             std::to_string(cell.y()) + "), cost=" + std::to_string(cost) +
             ", terrain=" + std::to_string(terrain);
    };
  if (!terrain_core::grid_cell_traversable(
      *snapshot.cost, *start_cell, occupied_cost_threshold_))
  {
    throw nav2_core::PlannerException(endpoint_error("start", start_xy, *start_cell));
  }
  if (!terrain_core::grid_cell_traversable(
      *snapshot.cost, *goal_cell, occupied_cost_threshold_))
  {
    throw nav2_core::PlannerException(endpoint_error("goal", goal_xy, *goal_cell));
  }

  const double start_yaw = poseYaw(start.pose.orientation);
  const auto & geo = snapshot.cost->geometry;
  const FootprintCollision footprint(
    snapshot.free_mask, geo.origin(), geo.resolution(), terrain_half_length_, terrain_half_width_);
  if (!footprint.clear(start_xy, start_yaw)) {
    throw nav2_core::PlannerException("start footprint overlaps an obstacle or map edge");
  }
  if (!footprint.clear(goal_xy, poseYaw(goal.pose.orientation))) {
    throw nav2_core::PlannerException("goal footprint overlaps an obstacle or map edge");
  }

  size_t nearest_index = 0, join_index = 0;
  std::string replan_reason;
  bool cache_safe = cachedPathSafe(
    start_xy, goal_xy, snapshot, nearest_index, join_index, replan_reason);
  nav_msgs::msg::Path trimmed;
  if (cache_safe) {
    trimmed = trimmedCachedPath(start, join_index);
    trimmed.poses.back().pose.orientation = goal.pose.orientation;
    if (!pathClear(trimmed, start_yaw, snapshot)) {
      cache_safe = false;
      replan_reason = "obstacle_entered_corridor";
    }
  }
  // Costmap updates may arrive while A* or MINCO is running. A changed map
  // must also accept the result, including a fallback after optional shortening.
  const auto recheck = [&](const nav_msgs::msg::Path & path) {
      if (!costmap_) {return;}
      const auto latest = makeSnapshot();
      if (latest.cost != snapshot.cost && !pathClear(path, start_yaw, latest)) {
        throw nav2_core::PlannerException("path blocked by a costmap update during planning");
      }
    };
  const auto return_cached = [&](const std::string & reason) {
      auto result = std::move(trimmed);
      const float path_start_s = nearest_index < cached_path_s_.size() ?
        static_cast<float>(cached_path_s_[nearest_index]) : 0.0F;
      publishPlanMeta(result.header, false, path_start_s, reason);
      return result;
    };

  const auto steady_now = std::chrono::steady_clock::now();
  if (have_lethal_source_count_ &&
    snapshot.lethal_source_count < last_lethal_source_count_ && cache_safe &&
    !optimization_pending_)
  {
    optimization_pending_ = true;
    optimization_pending_since_ = steady_now;
  }
  last_lethal_source_count_ = snapshot.lethal_source_count;
  have_lethal_source_count_ = true;

  bool optional_optimization = false;
  double cached_remaining_length = 0.0;
  if (cache_safe) {
    cached_remaining_length = nearest_index < cached_path_s_.size() && !cached_path_s_.empty() ?
      cached_path_s_.back() - cached_path_s_[nearest_index] : 0.0;
    const double check_period = 1.0 / optimization_check_frequency_;
    const bool stable_long_enough = optimization_pending_ &&
      steady_now - optimization_pending_since_ >=
      std::chrono::duration<double>(costmap_stable_time_);
    const bool check_due = last_optimization_attempt_.time_since_epoch().count() == 0 ||
      steady_now - last_optimization_attempt_ >= std::chrono::duration<double>(check_period);
    const bool cooldown_done = last_accepted_replan_.time_since_epoch().count() == 0 ||
      steady_now - last_accepted_replan_ >=
      std::chrono::duration<double>(optimization_cooldown_);
    const auto & topo = *snapshot.terrain.topology;
    optional_optimization = !topo.passage[topo.index(*start_cell)] &&
      stable_long_enough && check_due && cooldown_done &&
      cached_remaining_length > output_spacing_;
    if (!optional_optimization) {
      RCLCPP_DEBUG(node->get_logger(), "%s reused its safe cached path", name_.c_str());
      return return_cached("cache_trim");
    }
    last_optimization_attempt_ = steady_now;
    replan_reason = "costmap_improved";
  } else {
    if (have_cached_path_) {
      std_msgs::msg::Header header;
      header.stamp = node->now();
      header.frame_id = global_frame_;
      publishPlanMeta(header, false, 0.F, replan_reason, navigation::msg::PlanMeta::REPLANNING);
    }
    RCLCPP_INFO(
      node->get_logger(), "%s cache invalid: %s; starting full replan",
      name_.c_str(), replan_reason.c_str());
  }

  // Only optional shortening may fall back to the already validated path.
  const auto keep_cached = [&](const char * reason) {
      recheck(trimmed);
      optimization_pending_ = false;
      return return_cached(reason);
    };
  const terrain_core::SpatialGridAstar astar({obstacle_weight_, max_astar_expansions_});
  const auto search = astar.search(
    *snapshot.cost, *snapshot.direction, snapshot.terrain,
    *start_cell, *goal_cell, occupied_cost_threshold_, min_terrain_alignment_cosine_);
  if (!search.success) {
    if (optional_optimization) {return keep_cached("optimization_no_path");}
    throw nav2_core::PlannerException("terrain A* failed: " + search.error);
  }
  const auto anchors = simplifyRoute(search.route, start_xy, goal_xy, snapshot);
  if (anchors.size() < 2) {
    if (optional_optimization) {return keep_cached("optimization_invalid_seed");}
    throw nav2_core::PlannerException("terrain A* produced an invalid seed");
  }
  double astar_length = 0.0;
  for (size_t i = 1; i < anchors.size(); ++i) {
    astar_length += (anchors[i] - anchors[i - 1]).norm();
  }
  if (optional_optimization &&
    astar_length >= cached_remaining_length * (1.0 - minimum_length_improvement_ratio_))
  {
    RCLCPP_DEBUG(
      node->get_logger(),
      "%s kept path_id=%lu: candidate A* %.2f m vs cached %.2f m",
      name_.c_str(), static_cast<unsigned long>(path_id_), astar_length,
      cached_remaining_length);
    return keep_cached("optimization_not_better");
  }
  auto boundaries = makeMincoSeed(anchors, *snapshot.direction);
  const auto & topo = *snapshot.terrain.topology;
  // Near a wall, a full in-place turn to the first A* edge can clip a corner.
  // Start with a smaller clear turn and let MINCO bend the remaining approach.
  if (!topo.passage[topo.index(*start_cell)]) {
    auto & tangent = boundaries.front().tangent;
    const double heading = std::atan2(tangent.y(), tangent.x());
    double turn = std::remainder(heading - start_yaw, 2. * std::numbers::pi);
    while (std::abs(turn) > 0. &&
      !footprint.sweep(start_xy, start_yaw, start_xy, start_yaw + turn))
    {
      turn = std::abs(turn) < .001 ? 0. : .5 * turn;
      tangent = {std::cos(start_yaw + turn), std::sin(start_yaw + turn)};
    }
  }
  std::vector<bool> selected(topo.graph->passages.size() + 1, false);
  selected[0] = true;
  selected[topo.passage[topo.index(*start_cell)]] = true;
  for (size_t i = 1; i < search.route.raw_path.size(); ++i) {
    const auto & a = search.route.raw_path[i - 1];
    const auto & b = search.route.raw_path[i];
    if ((a - b).squaredNorm() <= 2) {continue;}
    for (const auto & step : terrain_core::trace_grid_crossings(
        topo.geometry, topo.geometry.cell_center(a), topo.geometry.cell_center(b)))
    {
      selected[topo.passage[topo.index(step.to)]] = true;
    }
    for (auto & knot:boundaries) {
      auto c = snapshot.cost->geometry.containing_cell(knot.position);
      if (c && (*c == a || *c == b || topo.passage[topo.index(*c)])) {knot.fixed = true;}
    }
  }
  std::vector<double> durations;
  durations.reserve(boundaries.size() - 1);
  for (size_t i = 0; i + 1 < boundaries.size(); ++i) {
    durations.push_back(
      std::max(
        (boundaries[i + 1].position - boundaries[i].position).norm(), 0.05));
  }

  terrain_core::MincoOptimizer::Params minco;
  minco.weights.energy = 0.8;
  minco.weights.time = 12.0;
  minco.weights.obstacle = minco_obstacle_weight_;
  minco.weights.curvature = minco_curvature_weight_;
  minco.weights.curvature_rate = minco_curvature_rate_weight_;
  minco.weights.directed_regularity = 1000.0;
  minco.weights.traversal_velocity_window = 0.0;
  minco.weights.traversal_alignment = minco_alignment_weight_;
  minco.weights.prohibited_traversal = 1000.0;
  // Leave a margin below the hard rate limit at gate transitions. A
  // large straight run-up penalty forces sharp turns on short landings.
  minco.weights.runup_curvature = 5.0;
  minco.geometry = {curvature_max_, .875 * curvature_rate_max_, 1.0e-6};
  // This is the smooth forward/backward transition band inside MINCO, not the
  // hard terrain alignment limit. A* and final validation enforce that limit.
  minco.directed_cosine_min = 0.1;
  minco.terrain_gate = {0.1, 0.9};
  minco.samples_per_segment = 16;
  minco.max_iterations = minco_max_iterations_;
  minco.optimizer.max_function_evaluations = std::max(800, minco_max_iterations_ * 3);
  minco.runup_body_norm_lo = 0.9;
  minco.runup_body_norm_hi = 0.95;
  minco.runup_saturation_length = 0.05;
  minco.runup_transition_distance = 0.1;

  std::string validation_error;
  terrain_core::MincoOptimizer::Result optimized;
  std_msgs::msg::Header header;
  header.frame_id = global_frame_;
  nav_msgs::msg::Path path;
  auto optimize = [&](const terrain_core::CostMap & cost) {
      optimized = terrain_core::MincoOptimizer(minco).optimize(
        boundaries, durations, cost, *snapshot.direction, snapshot.terrain);
      if (!optimized.success ||
        !validateTrajectory(optimized.trajectory, snapshot, validation_error)) {return false;}
      header.stamp = node->now();
      path = trajectoryToPath(optimized.trajectory, header, goal.pose.orientation);
      if (pathClear(path, start_yaw, snapshot)) {return true;}
      validation_error = "swept footprint or topology check failed";
      return false;
    };
  bool valid = optimize(*snapshot.cost);
  if (optimized.success && !valid &&
    std::find(selected.begin() + 1, selected.end(), true) != selected.end())
  {
    // A tight turn at a gate can peak between MINCO samples. Retry once
    // with finer sampling and more margin, keeping the same hard checks.
    minco.samples_per_segment = 48;
    minco.geometry = {.9 * curvature_max_, .75 * curvature_rate_max_, 1.0e-6};

    // Keep the smoother from clipping an adjacent, unselected passage.
    auto costs = snapshot.cost->data;
    for (size_t i = 0; i < costs.size(); ++i) {
      if (!selected[topo.passage[i]]) {costs[i] = nav2_costmap_2d::LETHAL_OBSTACLE;}
    }
    const terrain_core::CostMap corridor(topo.geometry, std::move(costs));
    valid = optimize(corridor);
  }
  if (!optimized.success) {
    if (optional_optimization) {return keep_cached("optimization_minco_failed");}
    throw nav2_core::PlannerException("MINCO failed: " + optimized.error);
  }
  if (!valid) {
    if (optional_optimization) {return keep_cached("optimization_validation_failed");}
    throw nav2_core::PlannerException("MINCO validation failed: " + validation_error);
  }
  if (optional_optimization &&
    optimized.trajectory.total_arc_length() >=
    cached_remaining_length * (1.0 - minimum_length_improvement_ratio_))
  {
    return keep_cached("optimization_not_better");
  }

  recheck(path);
  cached_topology_ = snapshot.terrain.topology->graph;
  cached_path_ = std::move(path);
  cached_path_s_.assign(cached_path_.poses.size(), 0.0);
  for (size_t i = 1; i < cached_path_.poses.size(); ++i) {
    const auto & a = cached_path_.poses[i - 1].pose.position;
    const auto & b = cached_path_.poses[i].pose.position;
    cached_path_s_[i] = cached_path_s_[i - 1] + std::hypot(b.x - a.x, b.y - a.y);
  }
  cached_goal_ = goal_xy;
  have_cached_path_ = true;
  optimization_pending_ = false;
  last_accepted_replan_ = std::chrono::steady_clock::now();
  ++path_id_;
  publishPlanMeta(header, true, 0.0F, replan_reason);
  const double planning_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - planning_started).count();
  RCLCPP_INFO(
    node->get_logger(),
    "%s accepted path_id=%lu: reason=%s, A* expansions=%d, seed=%zu, "
    "MINCO segments=%d, path=%.2f m, total=%.1f ms",
    name_.c_str(), static_cast<unsigned long>(path_id_), replan_reason.c_str(),
    search.route.expansions, anchors.size(),
    optimized.trajectory.segment_count(), optimized.trajectory.total_arc_length(), planning_ms);
  return cached_path_;
}

}  // namespace navigation

PLUGINLIB_EXPORT_CLASS(navigation::TerrainMincoPlanner, nav2_core::GlobalPlanner)
