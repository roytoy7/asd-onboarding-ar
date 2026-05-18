#ifndef MAP_MEMORY_NODE_HPP_
#define MAP_MEMORY_NODE_HPP_

#include "rclcpp/rclcpp.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include "map_memory_core.hpp"

class MapMemoryNode : public rclcpp::Node
{
public:
  MapMemoryNode();

private:
  robot::MapMemoryCore map_memory_;

  // Subscribers and Publisher
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Map data
  nav_msgs::msg::OccupancyGrid global_map_;
  nav_msgs::msg::OccupancyGrid latest_costmap_;

  // Robot pose
  double last_x = 0.0, last_y = 0.0;
  double robot_x_ = 0.0, robot_y_ = 0.0;
  double robot_yaw_ = 0.0;
  const double distance_threshold = 1.5;

  // Flags
  bool costmap_updated_ = false;

  // Callback for costmap updates
  void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

  // Callback for odometry updates
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  // Timer-based map update
  void updateMap();

  // Integrate the latest costmap into the global map
  void integrateCostmap();

  void initializeMap();
};

#endif
