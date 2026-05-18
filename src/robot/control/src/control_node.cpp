#include "control_node.hpp"

#include <cmath>

ControlNode::ControlNode() : Node("control"), control_(robot::ControlCore(this->get_logger()))
{
  // Initialize parameters
  lookahead_distance_ = 1.5; // Lookahead distance
  goal_tolerance_ = 0.1;     // Distance to consider the goal reached
  linear_speed_ = 0.5;       // Constant forward speed
  last_pos_ = geometry_msgs::msg::Point(); 

  // Subscribers and Publishers
  path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      "/path", 10, [this](const nav_msgs::msg::Path::SharedPtr msg)
      { current_path_ = msg; });

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom/filtered", 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg)
      { robot_odom_ = msg; });

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  // Timer
  control_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100), [this]()
      { controlLoop(); });
}

void ControlNode::controlLoop()
{
  // Skip control if no path or odometry data is available
  if (!current_path_ || !robot_odom_ || current_path_->poses.empty()) return;

  // Check for final goal
  const auto &robot_pos = robot_odom_->pose.pose.position;

  // Has goal been reached?
  const auto &final_goal = current_path_->poses.back().pose.position;
  double dist_to_goal = computeDistance(robot_pos, final_goal);
 
  if (dist_to_goal < goal_tolerance_)
  {
    RCLCPP_INFO(this->get_logger(), "Goal reached, stopping");
    geometry_msgs::msg::Twist stop;
    cmd_vel_pub_->publish(stop); // zero twist stops the robot
    // resets
    stuck_counter_ = 0;
    is_reversing_ = false;
    reverse_counter_ = 0;
    return;
  }

  // Checking if stuck
  double movement = computeDistance(robot_pos, last_pos_);
  if (movement < 0.01) stuck_counter_++;
  else
  {
    stuck_counter_ = 0;
    last_pos_ = robot_pos;
  }
  
  // Reverses if it is stuck
  if (is_reversing_)
  {
    geometry_msgs::msg::Twist reverse;
    reverse.linear.x = -0.2;
    reverse.angular.z = 1.0;
    cmd_vel_pub_->publish(reverse);
    reverse_counter_++;
    if (reverse_counter_ > 30)
    {
      is_reversing_ = false;
      reverse_counter_ = 0;
      stuck_counter_ = 0;
    }
    return;
  }

  if (stuck_counter_ > 20)
  {
    RCLCPP_WARN(this->get_logger(), "Physically stuck, reversing...");
    is_reversing_ = true;
    stuck_counter_ = 0;
    return;
  }

  // Find the lookahead point, normal case
  auto lookahead_point = findLookaheadPoint();
  if (!lookahead_point) {
    RCLCPP_WARN(this->get_logger(), "No lookahead point found");
    return;
  }
  // Compute velocity command
  auto cmd_vel = computeVelocity(*lookahead_point);
  
  // Publish the velocity command
  cmd_vel_pub_->publish(cmd_vel);
  
}

std::optional<geometry_msgs::msg::PoseStamped> ControlNode::findLookaheadPoint()
{
  // Logic to find the lookahead point on the path
  const auto &robot_pos = robot_odom_->pose.pose.position;

  for (const auto &pose : current_path_->poses)
  {
    double dist = computeDistance(robot_pos, pose.pose.position);
    if (dist >= lookahead_distance_)
    {
      return pose;
    }
  }
  return current_path_->poses.back();
}

geometry_msgs::msg::Twist ControlNode::computeVelocity(const geometry_msgs::msg::PoseStamped &target)
{
  // Logic to compute velocity commands
  geometry_msgs::msg::Twist cmd_vel;

  const auto &robot_pos = robot_odom_->pose.pose.position;
  double robot_yaw = extractYaw(robot_odom_->pose.pose.orientation);

  double dx = target.pose.position.x - robot_pos.x;
  double dy = target.pose.position.y - robot_pos.y;

  double angle_to_target = std::atan2(dy, dx);
  double angle_error = angle_to_target - robot_yaw;

  // Normalize to [-pi, pi]
  while (angle_error > M_PI)
    angle_error -= 2.0 * M_PI;
  while (angle_error < -M_PI)
    angle_error += 2.0 * M_PI;

  double abs_angle = std::abs(angle_error);
  cmd_vel.linear.x = linear_speed_ * std::max(0.3, 1.0 - abs_angle / M_PI);
  double curvature = 2.0 * std::sin(angle_error) / lookahead_distance_;
  cmd_vel.angular.z = linear_speed_ * curvature;

  return cmd_vel;
}

double ControlNode::computeDistance(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b)
{
  // Distance calculation between two points
  return std::hypot(a.x - b.x, a.y - b.y);
}

double ControlNode::extractYaw(const geometry_msgs::msg::Quaternion &quat)
{
  // Quaternion to yaw conversion
  double siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y);
  double cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z);
  return std::atan2(siny_cosp, cosy_cosp);
}


// Main function
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ControlNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
