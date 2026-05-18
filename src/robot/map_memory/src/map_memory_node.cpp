#include "map_memory_node.hpp"
#include <cmath>

MapMemoryNode::MapMemoryNode() : Node("map_memory"), map_memory_(robot::MapMemoryCore(this->get_logger()))
{
  // Initialize subscribers
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/costmap", 10, std::bind(&MapMemoryNode::costmapCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom/filtered", 10, std::bind(&MapMemoryNode::odomCallback, this, std::placeholders::_1));

  // Initialize publisher
  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);

  // Initialize timer
  timer_ = this->create_wall_timer(
      std::chrono::seconds(1), std::bind(&MapMemoryNode::updateMap, this));

  initializeMap();
  global_map_.header.stamp = this->now();
  map_pub_->publish(global_map_);
}

// Callback for costmap updates
void MapMemoryNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  // Store the latest costmap
  latest_costmap_ = *msg;
  costmap_updated_ = true;
}

// Callback for odometry updates
void MapMemoryNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_x_ = msg->pose.pose.position.x;
  robot_y_ = msg->pose.pose.position.y;

  auto q = msg->pose.pose.orientation;

  double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);

  robot_yaw_ = std::atan2(siny_cosp, cosy_cosp);
}

// Timer-based map update
void MapMemoryNode::updateMap()
{
  if (global_map_.data.empty())
    return;

  double dx = robot_x_ - last_x;
  double dy = robot_y_ - last_y;

  // Compute distance traveled
  double distance = std::sqrt(dx * dx + dy * dy);

  if (distance < distance_threshold || !costmap_updated_)
    return;

  integrateCostmap();

  last_x = robot_x_;
  last_y = robot_y_;
  costmap_updated_ = false;

  global_map_.header.stamp = this->now();
  map_pub_->publish(global_map_);
}

// Integrate the latest costmap into the global map
void MapMemoryNode::integrateCostmap()
{
  const auto &costmap = latest_costmap_;
  const int width = costmap.info.width;
  const int height = costmap.info.height;
  double resolution = costmap.info.resolution;

  // Transform and merge the latest costmap into the global map
  for (int y = 0; y < height; y++)
  {
    for (int x = 0; x < width; x++)
    {
      int val = costmap.data[y * width + x];

      if (val == -1)
        continue; // skips unknown cells

      // local costmap coordinates
      double lx = (x - width / 2.0) * resolution;
      double ly = (y - height / 2.0) * resolution;

      // odometry rotation
      double wx = std::cos(robot_yaw_) * lx - std::sin(robot_yaw_) * ly + robot_x_;
      double wy = std::sin(robot_yaw_) * lx + std::cos(robot_yaw_) * ly + robot_y_;

      // global grid index
      int gx = (wx - global_map_.info.origin.position.x) / global_map_.info.resolution;
      int gy = (wy - global_map_.info.origin.position.y) / global_map_.info.resolution;

      if (gx < 0 || gx >= global_map_.info.width ||
          gy < 0 || gy >= global_map_.info.height)
        continue;

      int idx = gy * global_map_.info.width + gx;

      // merging
      if (val > global_map_.data[idx])
      {
        global_map_.data[idx] = val;
      }
    }
  }
}

void MapMemoryNode::initializeMap()
{
  global_map_.header.frame_id = "map";

  global_map_.info.resolution = 0.05;
  global_map_.info.width = 1000;
  global_map_.info.height = 1000;

  global_map_.info.origin.position.x =
      -(global_map_.info.width * global_map_.info.resolution) / 2.0;

  global_map_.info.origin.position.y =
      -(global_map_.info.height * global_map_.info.resolution) / 2.0;

  global_map_.info.origin.orientation.w = 1.0;

  global_map_.data.resize(global_map_.info.width * global_map_.info.height, -1);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapMemoryNode>());
  rclcpp::shutdown();
  return 0;
}
