#ifndef CONTROL_NODE_HPP_
#define CONTROL_NODE_HPP_

#include "rclcpp/rclcpp.hpp"

#include "control_core.hpp"

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <optional>

class ControlNode : public rclcpp::Node
{
  public:
    ControlNode();

  private:
    robot::ControlCore control_;
    void controlLoop();
    
    std::optional<geometry_msgs::msg::PoseStamped> findLookaheadPoint(); 
    // to check if it gets stuck
    geometry_msgs::msg::Point last_pos_;
    int stuck_counter_ = 0;
    bool is_reversing_ = false;
    int reverse_counter_ = 0;

    geometry_msgs::msg::Twist computeVelocity(const geometry_msgs::msg::PoseStamped &target);

    double computeDistance(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b);

    double extractYaw(const geometry_msgs::msg::Quaternion &quat);

    // Subscribers and Publishers
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

    // Timer
    rclcpp::TimerBase::SharedPtr control_timer_;

    // Data
    nav_msgs::msg::Path::SharedPtr current_path_;
    nav_msgs::msg::Odometry::SharedPtr robot_odom_;

    // Parameters
    double lookahead_distance_;
    double goal_tolerance_;
    double linear_speed_;

};

#endif
