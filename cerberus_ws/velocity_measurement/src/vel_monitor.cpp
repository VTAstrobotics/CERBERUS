#include <cmath>
#include "velocity_measurement/vel_monitor.hpp"

VelMonitor::VelMonitor()
: Node("vel_monitor")
{
  reset_client_ = create_client<Reset>("/visual_slam/reset");
  sub_ = create_subscription<Odometry>(
    "/visual_slam/tracking/odometry", 10,
    std::bind(&VelMonitor::callback, this, std::placeholders::_1));
}

void VelMonitor::callback(const Odometry::SharedPtr msg)
{
  if (has_prev_) { // Compute speed knowing we have a prev message to compare to
    double dt = rclcpp::Time(msg->header.stamp).seconds() - rclcpp::Time(prev_.header.stamp).seconds();
    if (dt <= 0) return;

    // Linear velocity = distance / time
    auto curr_pos = msg->pose.pose.position, prev_pos = prev_.pose.pose.position;
    double lin = std::sqrt(std::pow(curr_pos.x - prev_pos.x, 2) +
                           std::pow(curr_pos.y - prev_pos.y, 2) +
                           std::pow(curr_pos.z - prev_pos.z, 2)) / dt;

    printf("linear: %.2f m/s\n", lin);

    // Reset VSLAM if velocity is too high
    if (lin > 5.0) {
      printf("Velocity too high -> resetting VSLAM\n");
      reset_client_->async_send_request(std::make_shared<Reset::Request>());
      has_prev_ = false;
      return;
    }
  }
  prev_ = *msg;
  has_prev_ = true;
}