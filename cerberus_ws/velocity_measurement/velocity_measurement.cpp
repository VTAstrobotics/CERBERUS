#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "isaac_ros_visual_slam_interfaces/srv/reset.hpp"

using Reset = isaac_ros_visual_slam_interfaces::srv::Reset;

rclcpp::Client<Reset>::SharedPtr reset_client;

bool has_prev = false;
nav_msgs::msg::Odometry prev;

void callback(const nav_msgs::msg::Odometry::SharedPtr msg)

  if (has_prev) { // Compute speed knowing we have a prev message information to do so
    double dt = rclcpp::Time(msg->header.stamp).seconds() - rclcpp::Time(prev.header.stamp).seconds();
    if (dt <= 0) return;

    // Linear velocity = distance / time
    auto curr_pos = msg->pose.pose.position, prev_pos = prev.pose.pose.position;
    double lin = std::sqrt(std::pow(curr_pos.x-prev_pos.x,2) + std::pow(curr_pos.y-prev_pos.y,2) + std::pow(curr_pos.z-prev_pos.z,2)) / dt;


    printf("linear: %.2f m/s", lin);

    // Reset VSLAM if velocity is too high
    if (lin > 5.0) {
      printf("Velocity too high -> resetting VSLAM\n");
      reset_client->async_send_request(std::make_shared<Reset::Request>());
      has_prev = false;
      return;
    }
  }
  prev = *msg;
  has_prev = true;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("vel_monitor");
  reset_client = node->create_client<Reset>("/visual_slam/reset");
  auto sub = node->create_subscription<nav_msgs::msg::Odometry>(
    "/visual_slam/tracking/odometry", 10, callback);
  rclcpp::spin(node);
  rclcpp::shutdown();
}