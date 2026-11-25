#pragma once

#include <array>
#include <cmath>

namespace drive
{

struct DrivetrainConfig
{
  double wheelbase{0.90};          // Distance between front/rear axles (m)
  double track_width{0.8021};      // From Drive CDR p. 10 (802.1 mm)
  double wheel_radius{0.165};      // Wheel radius (m)
  double drive_gear_ratio{50.0};   // From Drive CDR p. 9 (1:50)
  double steer_gear_ratio{1.0};    // Steering gearbox reduction
  double max_wheel_speed{1.10};    // From Drive CDR p. 9 (1.10 m/s)
  double deadband{1e-3};
};

struct WheelCommands
{
  std::array<double, 4> motor_velocities{0.0, 0.0, 0.0, 0.0};  // rad/s (FL, FR, RL, RR)
  std::array<double, 4> steer_positions{0.0, 0.0, 0.0, 0.0};   // rad   (FL, FR, RL, RR)
};

class SwerveKinematics {
public:
  explicit SwerveKinematics(const DrivetrainConfig & config);

  WheelCommands computeWheelCommands(double vx, double vy, double omega);
  void updateConfig(const DrivetrainConfig & config);

private:
  static double normalizeAngle(double angle);

  DrivetrainConfig cfg_;
  std::array<std::array<double, 2>, 4> wheel_positions_{};
  std::array<double, 4> last_angles_{0.0, 0.0, 0.0, 0.0};
};

}  // namespace drive
