#pragma once

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "isaac_ros_visual_slam_interfaces/srv/reset.hpp"
#include "isaac_ros_visual_slam_interfaces/srv/set_slam_pose.hpp"

class VelMonitor : public rclcpp::Node
{
public:
  VelMonitor();

private:
  using Odometry = nav_msgs::msg::Odometry;
  using Reset = isaac_ros_visual_slam_interfaces::srv::Reset;
  using SetSlamPose = isaac_ros_visual_slam_interfaces::srv::SetSlamPose;

  void callback(const Odometry::SharedPtr msg);
  void reset_vslam();

  rclcpp::Subscription<Odometry>::SharedPtr sub_;
  rclcpp::Client<Reset>::SharedPtr reset_client_;
  rclcpp::Client<SetSlamPose>::SharedPtr set_pose_client_;   

  bool has_prev_ = false;
  bool resetting_ = false;
  Odometry prev_;
};
