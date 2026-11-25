#include "drive/kinematics.hpp"
#include <algorithm>

namespace drive
{

SwerveKinematics::SwerveKinematics(const DrivetrainConfig & config)
{
  updateConfig(config);
}

void SwerveKinematics::updateConfig(const DrivetrainConfig & config)
{
  cfg_ = config;
  const double half_l = cfg_.wheelbase / 2.0;
  const double half_w = cfg_.track_width / 2.0;

  // Standard ROS body frame (+X forward, +Y left): FL, FR, RL, RR
  wheel_positions_ = {{
    {half_l, half_w},      // Front-Left
    {half_l, -half_w},     // Front-Right
    {-half_l, half_w},     // Rear-Left
    {-half_l, -half_w}     // Rear-Right
  }};
}

WheelCommands SwerveKinematics::computeWheelCommands(double vx, double vy, double omega)
{
  WheelCommands cmd;

  // 1. Deadband check: zero drive speed, hold current steering angles
  if (std::abs(vx) < cfg_.deadband &&
    std::abs(vy) < cfg_.deadband &&
    std::abs(omega) < cfg_.deadband)
  {
    for (size_t i = 0; i < 4; ++i) {
      cmd.steer_positions[i] = last_angles_[i] * cfg_.steer_gear_ratio;
    }
    return cmd;
  }

  std::array<double, 4> speeds{};
  std::array<double, 4> angles{};
  double max_speed = 0.0;

  // 2. Inverse kinematics & shortest-path wheel flipping
  for (size_t i = 0; i < 4; ++i) {
    const double x_i = wheel_positions_[i][0];
    const double y_i = wheel_positions_[i][1];

    const double v_ix = vx - omega * y_i;
    const double v_iy = vy + omega * x_i;

    speeds[i] = std::hypot(v_ix, v_iy);
    angles[i] = std::atan2(v_iy, v_ix);

    const double diff = normalizeAngle(angles[i] - last_angles_[i]);
    if (std::abs(diff) > M_PI_2) {
      angles[i] = normalizeAngle(angles[i] + M_PI);
      speeds[i] = -speeds[i];
    }

    max_speed = std::max(max_speed, std::abs(speeds[i]));
  }

  // 3. Proportional speed desaturation
  if (max_speed > cfg_.max_wheel_speed) {
    const double scale = cfg_.max_wheel_speed / max_speed;
    for (double & s : speeds) {
      s *= scale;
    }
  }

  last_angles_ = angles;

  // 4. Scale linear speed (m/s) -> motor velocity (rad/s) and steering angle -> shaft pos
  for (size_t i = 0; i < 4; ++i) {
    const double wheel_angular_vel = speeds[i] / cfg_.wheel_radius;
    cmd.motor_velocities[i] = wheel_angular_vel * cfg_.drive_gear_ratio;
    cmd.steer_positions[i] = angles[i] * cfg_.steer_gear_ratio;
  }

  return cmd;
}

double SwerveKinematics::normalizeAngle(double angle)
{
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (angle < 0.0) {
    angle += 2.0 * M_PI;
  }
  return angle - M_PI;
}

}  // namespace drive
