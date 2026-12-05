#include "velocity_measurement/vel_monitor.hpp"
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

VelMonitor::VelMonitor() : Node("vel_monitor") {
  reset_client_ = create_client<Reset>("/visual_slam/reset");
  sub_ = create_subscription<Odometry>(
      "/visual_slam/tracking/odometry", 10,
      std::bind(&VelMonitor::callback, this, std::placeholders::_1));
}

void VelMonitor::callback(const Odometry::SharedPtr msg) {
  if (has_prev_) { // Compute speed knowing we have a prev message to compare to
    double dt = rclcpp::Time(msg->header.stamp).seconds() -
                rclcpp::Time(prev_.header.stamp).seconds();
    if (dt <= 0)
      return;

    // Linear velocity = distance / time
    auto c = msg->pose.pose.position, p = prev_.pose.pose.position;
    Eigen::Vector3d curr_pos(c.x, c.y, c.z);
    Eigen::Vector3d prev_pos(p.x, p.y, p.z);
    double lin = (curr_pos - prev_pos).norm() / dt;

    printf("linear: %.2f m/s\n", lin);

    // Reset VSLAM if velocity is too high
    if (lin > 5.0) {
      printf("Velocity too high -> resetting VSLAM\n");
      reset_client_->async_send_request(std::make_shared<Reset::Request>());
      has_prev_ = false;
      return;
    }

    // check the angular velocity 2 ways in case the field isn't populated
    auto orientation = msg->pose.pose.orientation;
    auto last_o = prev_.pose.pose.orientation;
    Eigen::Quaterniond current_orientation(orientation.w, orientation.x,
                                           orientation.y, orientation.z);
    Eigen::Quaterniond qdot(
        (orientation.w - last_o.w) / dt, (orientation.x - last_o.x) / dt,
        (orientation.y - last_o.y) / dt, (orientation.z - last_o.z) / dt);

    auto angular_vel_body =
        2.0 * (current_orientation.conjugate() * qdot).vec();
  }
  prev_ = *msg;
  has_prev_ = true;
}
<<<<<<< HEAD:cerberus_ws/velocity_measurement/src/vel_monitor.cpp
=======

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<VelMonitor>();
  rclcpp::shutdown();
  return 0;
}
>>>>>>> 2795568 (Added main to cpp):cerberus_ws/velocity_measurement/src 2/vel_monitor.cpp
