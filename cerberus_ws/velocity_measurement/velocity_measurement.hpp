#pragma once

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "isaac_ros_visual_slam_interfaces/srv/reset.hpp"

class VelMonitor : public rclcpp::Node
{
public:
  VelMonitor();

private:
  using Odometry = nav_msgs::msg::Odometry;
  using Reset = isaac_ros_visual_slam_interfaces::srv::Reset;

  void callback(const Odometry::SharedPtr msg);

  rclcpp::Subscription<Odometry>::SharedPtr sub_;
  rclcpp::Client<Reset>::SharedPtr reset_client_;

  bool has_prev_ = false;
  Odometry prev_;
};