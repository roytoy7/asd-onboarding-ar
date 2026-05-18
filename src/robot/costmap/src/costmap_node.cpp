#include <chrono>
#include <memory>
#include <cmath>

#include "costmap_node.hpp"

CostmapNode::CostmapNode() : Node("costmap"), costmap_(robot::CostmapCore(this->get_logger()))
{
  // Initialize the constructs and their parameters
  width_ = 200;
  height_ = 200;
  resolution_ = 0.1;

  grid_ = std::vector<std::vector<int>>(height_, std::vector<int>(width_, 0));
  lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/lidar", 10, std::bind(&CostmapNode::lidarCallback, this, std::placeholders::_1));
  costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap",10);
}

void CostmapNode::lidarCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
  initializeCostmap();

  for (size_t i = 0; i < scan->ranges.size(); ++i)
  {
    double angle = scan->angle_min + i * scan->angle_increment;
    double range = scan->ranges[i];
    if (!std::isfinite(range) || range > scan->range_max || range < scan->range_min)
    {
      continue;
    }
    // Calculate grid coordinates
    int x_grid, y_grid;
    convertToGrid(range, angle, x_grid, y_grid);
    markObstacle(x_grid, y_grid);
  }

  inflateObstacles();
  publishCostmap();
}

void CostmapNode::initializeCostmap()
{
  for (auto &row : grid_)
  {
    std::fill(row.begin(), row.end(), 0);
  }
}

void CostmapNode::convertToGrid(double range, double angle, int &x_grid, int &y_grid)
{
  double x = range * std::cos(angle);
  double y = range * std::sin(angle);

  x_grid = static_cast<int>(std::floor(x / resolution_)) + width_ / 2;
  y_grid = static_cast<int>(std::floor(y / resolution_)) + height_ / 2;
}

void CostmapNode::markObstacle(int x_grid, int y_grid)
{
  if (x_grid >= 0 && x_grid < width_ && y_grid >= 0 && y_grid < height_)
  {
    grid_[y_grid][x_grid] = 100;
  }
}

void CostmapNode::inflateObstacles()
{
  double inflation_radius = 1.0; // 1.0m
  int inflation_radius_cells = static_cast<int>(std::ceil(inflation_radius / resolution_));
  
  int max_cost = 100;

  auto inflated_grid = grid_; // creates copy

  for (int y = 0; y < height_; y++)
  {
    for (int x = 0; x < width_; x++)
    {
      if (grid_[y][x] == 100) // if there's an object
      {
        inflated_grid[y][x] = 100;
        for (int dy = -inflation_radius_cells;
             dy <= inflation_radius_cells;
             dy++)
        {
          for (int dx = -inflation_radius_cells;
               dx <= inflation_radius_cells;
               dx++)
          {
            int nx = x + dx; // 1m left -> 1m `right
            int ny = y + dy; // 1m below -> 1m above

            if (nx < 0 ||nx >= width_ ||ny < 0 ||ny >= height_)
            {
              continue; // if invalid position (out of bounds)
            }

            double distance = std::sqrt(dx * dx + dy * dy) * resolution_;

            if (distance > inflation_radius)
            {
              continue; // if more than 1m away don't assign cost
            }

            int cost = static_cast<int>(max_cost * (1.0 - distance / inflation_radius));
            cost = std::max(cost, 1); // clamp minimum to 1
            if (cost > inflated_grid[ny][nx])
            {
              inflated_grid[ny][nx] = cost; // only assign cost if calculated cost is higher
            }
          }
        }
      }
    }
  }
  grid_ = inflated_grid; // grid is now the inflated grid that was made
}

void CostmapNode::publishCostmap() {
  nav_msgs::msg::OccupancyGrid msg;

  msg.header.stamp = this->now();

  msg.header.frame_id = "base_link"; // to show robot-centered
  msg.info.resolution = resolution_;
  msg.info.width = width_;
  msg.info.height = height_;
  
  // aligns coordinates
  msg.info.origin.position.x = -(width_ * resolution_) / 2.0;
  msg.info.origin.position.y = -(height_ * resolution_) / 2.0;
  msg.info.origin.orientation.w = 1.0;

  msg.data.resize(width_ * height_);

  int idx = 0;
  for (int y = 0; y < height_; y++)
  {
    for (int x = 0; x < width_; x++)
    {
      msg.data[idx++] = grid_[y][x];
    }
  }

  costmap_pub_->publish(msg);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostmapNode>());
  rclcpp::shutdown();
  return 0;
}