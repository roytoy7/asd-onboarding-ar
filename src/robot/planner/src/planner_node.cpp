#include "planner_node.hpp"
#include <cmath>

PlannerNode::PlannerNode()
    : Node("planner_node"),
      planner_(robot::PlannerCore(this->get_logger())),
      state_(State::WAITING_FOR_GOAL)
{
  // Subscribers
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", 10, std::bind(&PlannerNode::mapCallback, this, std::placeholders::_1));
  goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      "/goal_point", 10, std::bind(&PlannerNode::goalCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom/filtered", 10, std::bind(&PlannerNode::odomCallback, this, std::placeholders::_1));

  // Publisher
  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path", 10);

  // Timer
  timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500), std::bind(&PlannerNode::timerCallback, this));
}

void PlannerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  current_map_ = *msg;
  if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL)
  {
    if (goalReached())
    {
      state_ = State::WAITING_FOR_GOAL;
    }
    else
    {
      planPath();
    }
  }
}

void PlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  goal_ = *msg;
  goal_received_ = true;
  state_ = State::WAITING_FOR_ROBOT_TO_REACH_GOAL;
  planPath();
}

void PlannerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_pose_ = msg->pose.pose;
  odom_received_ = true;
}

void PlannerNode::timerCallback()
{
  if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL)
  {
    if (goalReached())
    {
      RCLCPP_INFO(this->get_logger(), "Goal reached!");
      state_ = State::WAITING_FOR_GOAL;
    }
    else
    {
      // Check if robot has made progress
      double dx = robot_pose_.position.x - last_pose_.position.x;
      double dy = robot_pose_.position.y - last_pose_.position.y;
      double progress = std::hypot(dx, dy);

      if (progress < 0.05) // if robot hasn't moved much
      {
        RCLCPP_WARN(this->get_logger(), "Robot appears stuck, replanning...");
        planPath();
      }

      last_pose_ = robot_pose_;
    }
  }
}

bool PlannerNode::goalReached()
{
  double dx = goal_.point.x - robot_pose_.position.x;
  double dy = goal_.point.y - robot_pose_.position.y;
  return std::sqrt(dx * dx + dy * dy) < 0.5; // Threshold for reaching the goal
}

void PlannerNode::planPath()
{
  if (!goal_received_ || current_map_.data.empty() || !odom_received_)
  {
    RCLCPP_WARN(this->get_logger(), "Missing map, goal, or odometry!");
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Planning path...");

  CellIndex start, goal;

  double resolution = current_map_.info.resolution;
  double origin_x = current_map_.info.origin.position.x;
  double origin_y = current_map_.info.origin.position.y;

  // Robot -> grid
  start.x = static_cast<int>((robot_pose_.position.x - origin_x) / resolution);
  start.y = static_cast<int>((robot_pose_.position.y - origin_y) / resolution);

  // Goal -> grid
  goal.x = static_cast<int>((goal_.point.x - origin_x) / resolution);
  goal.y = static_cast<int>((goal_.point.y - origin_y) / resolution);

  std::priority_queue<
      AStarNode,
      std::vector<AStarNode>,
      CompareF>
      open_set;

  std::unordered_map<CellIndex, double, CellIndexHash> g_score;
  std::unordered_map<CellIndex, CellIndex, CellIndexHash> came_from;
  std::unordered_set<CellIndex, CellIndexHash> closed_set;

  g_score[start] = 0.0;

  double h = std::hypot(goal.x - start.x, goal.y - start.y);

  open_set.push(AStarNode(start, h));

  std::vector<CellIndex> directions = {
    CellIndex(1, 0),
    CellIndex(-1, 0),
    CellIndex(0, 1),
    CellIndex(0, -1),
    CellIndex(1, 1),
    CellIndex(-1, -1),
    CellIndex(1, -1),
    CellIndex(-1, 1)};

  bool found_path = false;

  while (!open_set.empty())
  {
    CellIndex current = open_set.top().index;
    open_set.pop();

    if (closed_set.count(current)) continue;
    closed_set.insert(current);

    if (current == goal)
    {
      found_path = true;
      break;
    }

    for (const auto &dir : directions)
    {
      CellIndex neighbor(current.x + dir.x, current.y + dir.y);

      // Bounds check
      if (neighbor.x < 0 || neighbor.x >= current_map_.info.width ||
          neighbor.y < 0 || neighbor.y >= current_map_.info.height)
      {
        continue;
      }

      // diagonal check
      if (dir.x != 0 && dir.y != 0) // if diagonal
      {
        // check if both cardinal neighbors are free
        int idx1 = current.y * current_map_.info.width + (current.x + dir.x);
        int idx2 = (current.y + dir.y) * current_map_.info.width + current.x;
        if (current_map_.data[idx1] > 20 || current_map_.data[idx2] > 20) continue;
      }

      int idx = neighbor.y * current_map_.info.width + neighbor.x;

      // Obstacle check
      if (current_map_.data[idx] > 50)
      {
        continue;
      }

      double tentative_g =
          g_score[current] +
          std::hypot(dir.x, dir.y);

      if (!g_score.count(neighbor) ||
          tentative_g < g_score[neighbor])
      {
        came_from[neighbor] = current;
        g_score[neighbor] = tentative_g;

        double heuristic =
            std::hypot(goal.x - neighbor.x,
                       goal.y - neighbor.y);

        double f =
            tentative_g + heuristic;

        open_set.push(
            AStarNode(neighbor, f));
      }
    }
  }

  if (!found_path)
  {
    RCLCPP_WARN(
        this->get_logger(),
        "No path found!");
    return;
  }

  // Reconstructing path from came_from
  nav_msgs::msg::Path path;
  path.header.stamp = this->get_clock()->now();
  path.header.frame_id = "map";
 
  CellIndex current = goal;

  while (current != start)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = (current.x + 0.5) * resolution + origin_x;
    pose.pose.position.y = (current.y + 0.5) * resolution + origin_y;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);

    current = came_from[current];
  }

  // Add start position
  geometry_msgs::msg::PoseStamped start_pose;
  start_pose.header.frame_id = "map";

  start_pose.pose.position.x = (start.x+0.5) * resolution + origin_x;
  start_pose.pose.position.y = (start.y+0.5) * resolution + origin_y;
  start_pose.pose.orientation.w = 1.0;
  path.poses.push_back(start_pose);
  std::reverse(path.poses.begin(), path.poses.end());

  RCLCPP_INFO(this->get_logger(),
    "Published path with %ld poses. Start=(%d,%d), Goal=(%d,%d)",
    path.poses.size(),
    start.x, start.y,
    goal.x, goal.y);

  path_pub_->publish(path);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
