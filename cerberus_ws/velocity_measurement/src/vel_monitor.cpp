#include "velocity_measurement/vel_monitor.hpp"
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/src/Core/Matrix.h>
#include <cmath>

VelMonitor::VelMonitor() : Node("vel_monitor") {
  reset_client_ = create_client<Reset>("/visual_slam/reset");
  set_pose_client_ = create_client<SetSlamPose>("/visual_slam/set_slam_pose");   
  sub_ = create_subscription<Odometry>(
      "/visual_slam/tracking/odometry", 10,
      std::bind(&VelMonitor::callback, this, std::placeholders::_1));
}

void VelMonitor::callback(const Odometry::SharedPtr msg) {
  if (resetting_) {
    return;
  }
  if (has_prev_) { // Compute speed knowing we have a prev message to compare to
    double dt = rclcpp::Time(msg->header.stamp).seconds() -
                rclcpp::Time(prev_.header.stamp).seconds();
    if (dt <= 0) {
      return;
    }

    // Linear velocity = distance / time
    auto c = msg->pose.pose.position, p = prev_.pose.pose.position;
    Eigen::Vector3d curr_pos(c.x, c.y, c.z);
    Eigen::Vector3d prev_pos(p.x, p.y, p.z);
    double lin = (curr_pos - prev_pos).norm() / dt;

    printf("linear: %.2f m/s\n", lin);

    // Reset VSLAM if velocity is too high
    if (lin >= 5.0) {
      printf("Velocity too high -> resetting VSLAM\n");
      reset_vslam();
      return;
    }

    // check the angular velocity 2 ways in case the field isn't populated
    auto orientation = msg->pose.pose.orientation;
    auto last_o = prev_.pose.pose.orientation;


    Eigen::Quaterniond current_orientation(orientation.w, orientation.x,
                                           orientation.y, orientation.z);
    //numerical derivative of the quaterion, kinda like angular velocity
    Eigen::Quaterniond qdot(
        (orientation.w - last_o.w) / dt, (orientation.x - last_o.x) / dt,
        (orientation.y - last_o.y) / dt, (orientation.z - last_o.z) / dt);


      //magnitude of the angular velocity using quaternion formula
    auto angular_vel_body =
        2.0 * (current_orientation.conjugate() * qdot).vec();

    if (angular_vel_body.norm() >= 2) {
      
      printf("Angular Velocity too high -> resetting VSLAM\n");
      reset_client_->async_send_request(std::make_shared<Reset::Request>());
      has_prev_ = false;
      return;
    }

    Eigen::Vector3d angular_vel{msg->twist.twist.angular.x,
                                msg->twist.twist.angular.y,
                                msg->twist.twist.angular.z};

    if (angular_vel.norm() >= 2) {
      printf("Angular Velocity too high -> resetting VSLAM\n");
      reset_client_->async_send_request(std::make_shared<Reset::Request>());
      has_prev_ = false;
      return;
    }


  }

  
  prev_ = *msg;
  has_prev_ = true;
}
// Reset the vslam and find the last good position at (prev_)
void VelMonitor::reset_vslam() {
  resetting_ = true;
  auto last_good_pose = prev_.pose.pose;

<<<<<<< HEAD
int main(int argc, char **argv) {
=======
  reset_client_->async_send_request(
      std::make_shared<Reset::Request>(),
      [this, last_good_pose](rclcpp::Client<Reset>::SharedFuture) {
        auto req = std::make_shared<SetSlamPose::Request>();
        req->pose = last_good_pose;
        set_pose_client_->async_send_request(
            req, [this](rclcpp::Client<SetSlamPose>::SharedFuture) {
              resetting_ = false;
            });
      });
}

int main(int argc, char ** argv) {
>>>>>>> 9fd45f2 (Fix main and add vslam reset)
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VelMonitor>());
  rclcpp::shutdown();
  return 0;
}
