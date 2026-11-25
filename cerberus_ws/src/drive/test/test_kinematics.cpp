#include <gtest/gtest.h>
#include <cmath>
#include "drive/kinematics.hpp"

using drive::DrivetrainConfig;
using drive::SwerveKinematics;
using drive::WheelCommands;

class SwerveKinematicsTest : public ::testing::Test {
protected:
  void SetUp() override
  {
    cfg_.wheelbase = 0.90;
    cfg_.track_width = 0.8021;     // From Drive CDR
    cfg_.wheel_radius = 0.165;
    cfg_.drive_gear_ratio = 50.0;  // From Drive CDR (1:50)
    cfg_.steer_gear_ratio = 1.0;
    cfg_.max_wheel_speed = 1.10;   // From Drive CDR (1.10 m/s)
    cfg_.deadband = 1e-3;

    solver_ = std::make_unique<SwerveKinematics>(cfg_);
  }

  DrivetrainConfig cfg_;
  std::unique_ptr<SwerveKinematics> solver_;
  const double kTol = 1e-5;
};

// 1. Pure Forward Translation (+X)
TEST_F(SwerveKinematicsTest, PureForwardDrive) {
  const double vx = 0.55;  // m/s
  WheelCommands cmd = solver_->computeWheelCommands(vx, 0.0, 0.0);

  const double expected_motor_vel = (vx / cfg_.wheel_radius) * cfg_.drive_gear_ratio;

  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(cmd.steer_positions[i], 0.0, kTol);
    EXPECT_NEAR(cmd.motor_velocities[i], expected_motor_vel, kTol);
  }
}

// 2. Pure Sideways Crabbing (+Y)
TEST_F(SwerveKinematicsTest, PureCrabDrive) {
  const double vy = 0.50;
  WheelCommands cmd = solver_->computeWheelCommands(0.0, vy, 0.0);

  const double expected_motor_vel = (vy / cfg_.wheel_radius) * cfg_.drive_gear_ratio;

  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(cmd.steer_positions[i], M_PI_2, kTol);
    EXPECT_NEAR(cmd.motor_velocities[i], expected_motor_vel, kTol);
  }
}

// 3. Zero-Radius Point Turn (Pure Yaw)
TEST_F(SwerveKinematicsTest, ZeroRadiusSpin) {
  const double omega = 1.0;  // rad/s CCW
  WheelCommands cmd = solver_->computeWheelCommands(0.0, 0.0, omega);

  const double half_l = cfg_.wheelbase / 2.0;
  const double half_w = cfg_.track_width / 2.0;
  const double turn_radius = std::hypot(half_l, half_w);
  const double expected_motor_vel = ((omega * turn_radius) / cfg_.wheel_radius) *
    cfg_.drive_gear_ratio;

  // All wheels should spin at identical speed tangent to the turning circle
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(std::abs(cmd.motor_velocities[i]), expected_motor_vel, kTol);
  }

  // Front-Left (+x, +y) points toward (-y, +x) -> +90 deg < angle < +180 deg
  EXPECT_GT(cmd.steer_positions[0], -M_PI_2);
  EXPECT_LT(cmd.steer_positions[0], 0.0);
  EXPECT_LT(cmd.motor_velocities[0], 0.0);
}

// 4. Shortest-Path Wheel Flipping (Reversing without 180-deg pod rotation)
TEST_F(SwerveKinematicsTest, ReverseFlipsWheelDirectionInsteadOfSteering) {
  // First drive forward so steering angles are locked at 0.0 rad
  solver_->computeWheelCommands(0.5, 0.0, 0.0);

  // Now command reverse (-0.5 m/s)
  WheelCommands cmd = solver_->computeWheelCommands(-0.5, 0.0, 0.0);

  const double expected_motor_vel = (-0.5 / cfg_.wheel_radius) * cfg_.drive_gear_ratio;

  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(cmd.steer_positions[i], 0.0, kTol);
    EXPECT_NEAR(cmd.motor_velocities[i], expected_motor_vel, kTol);
  }
}

// 5. Deadband Angle Hold (Releasing joystick shouldn't snap wheels back to 0)
TEST_F(SwerveKinematicsTest, ZeroCommandHoldsLastSteeringAngles) {
  // Command 45-degree diagonal motion
  solver_->computeWheelCommands(0.5, 0.5, 0.0);

  // Stop the rover
  WheelCommands cmd = solver_->computeWheelCommands(0.0, 0.0, 0.0);

  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(cmd.motor_velocities[i], 0.0, kTol);
    EXPECT_NEAR(cmd.steer_positions[i], M_PI_4, kTol);
  }
}

// 6. Proportional Speed Desaturation (Clamping above 1.10 m/s)
TEST_F(SwerveKinematicsTest, DesaturatesSpeedsAboveMaxLimit) {
  // Command 2.20 m/s forward (2x the 1.10 m/s limit)
  WheelCommands cmd = solver_->computeWheelCommands(2.20, 0.0, 0.0);

  const double max_motor_vel = (cfg_.max_wheel_speed / cfg_.wheel_radius) * cfg_.drive_gear_ratio;

  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(cmd.motor_velocities[i], max_motor_vel, kTol);
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
