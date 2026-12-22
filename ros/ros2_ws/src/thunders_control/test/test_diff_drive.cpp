// Copyright 2024 Thunders Robotic Team
//
// Host-runnable gtest suite for the pure drive kinematics. The omni-X
// equations are checked against the firmware values (Core/Src/motor_control.c).

#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "thunders_control/diff_drive_controller.hpp"

namespace
{

constexpr double kEps = 1e-9;

TEST(DiffDriveController, OmniXForwardTranslation)
{
  thunders_control::DiffDriveController drive;
  thunders_control::DriveParams params;  // omni_x defaults
  drive.init(params);

  std::array<double, 4> wheels{};
  drive.body_to_wheels(0.2, 0.0, 0.0, wheels);
  const double expected = 0.2 / std::sqrt(2.0) / params.wheel_radius;
  EXPECT_NEAR(wheels[0], expected, kEps);  // FL
  EXPECT_NEAR(wheels[1], expected, kEps);  // FR
  EXPECT_NEAR(wheels[2], expected, kEps);  // RL
  EXPECT_NEAR(wheels[3], expected, kEps);  // RR
}

TEST(DiffDriveController, OmniXPureSpin)
{
  thunders_control::DiffDriveController drive;
  drive.init(thunders_control::DriveParams{});

  std::array<double, 4> wheels{};
  drive.body_to_wheels(0.0, 0.0, 1.0, wheels);
  EXPECT_GT(wheels[0], 0.0);  // FL spins forward
  EXPECT_GT(wheels[2], 0.0);  // RL spins forward
  EXPECT_LT(wheels[1], 0.0);  // FR spins backward
  EXPECT_LT(wheels[3], 0.0);  // RR spins backward
}

TEST(DiffDriveController, OmniXRoundtrip)
{
  thunders_control::DiffDriveController drive;
  drive.init(thunders_control::DriveParams{});

  std::array<double, 4> wheels{};
  drive.body_to_wheels(0.3, -0.1, 0.4, wheels);
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  drive.wheels_to_body(wheels, vx, vy, wz);
  EXPECT_NEAR(vx, 0.3, 1e-9);
  EXPECT_NEAR(vy, -0.1, 1e-9);
  EXPECT_NEAR(wz, 0.4, 1e-9);
}

TEST(DiffDriveController, DifferentialMode)
{
  thunders_control::DiffDriveController drive;
  thunders_control::DriveParams params;
  params.geometry = thunders_control::DriveGeometry::DIFFERENTIAL;
  drive.init(params);

  std::array<double, 4> wheels{};
  drive.body_to_wheels(0.4, 0.0, 0.0, wheels);
  // Straight line: all four wheels equal.
  EXPECT_NEAR(wheels[0], wheels[1], kEps);
  EXPECT_NEAR(wheels[2], wheels[3], kEps);
  EXPECT_NEAR(wheels[0], 0.4 / params.wheel_radius, kEps);

  // Pure yaw: left and right wheels counter-rotate.
  drive.body_to_wheels(0.0, 0.0, 1.0, wheels);
  EXPECT_LT(wheels[0], 0.0);  // left backward
  EXPECT_GT(wheels[1], 0.0);  // right forward
}

TEST(DiffDriveController, SlewRateLimit)
{
  thunders_control::DiffDriveController drive;
  drive.init(thunders_control::DriveParams{});

  const std::array<double, 4> previous{4.5, -4.5, 5.0, -5.0};
  const std::array<double, 4> target{100.0, -100.0, 5.0, -5.0};
  const auto limited = drive.limit_wheel_speed(previous, target, 1.0);
  EXPECT_NEAR(limited[0], 5.5, kEps);   // ramped up one step
  EXPECT_NEAR(limited[1], -5.5, kEps);  // ramped down one step
  EXPECT_NEAR(limited[2], 5.0, kEps);   // already at target: unchanged
  EXPECT_NEAR(limited[3], -5.0, kEps);
}

TEST(DiffDriveController, WheelSpeedClamp)
{
  thunders_control::DiffDriveController drive;
  thunders_control::DriveParams params;
  params.max_wheel_speed = 16.0;
  drive.init(params);

  const std::array<double, 4> previous{0.0, 0.0, 0.0, 0.0};
  const std::array<double, 4> target{999.0, -999.0, 0.0, 0.0};
  const auto limited = drive.limit_wheel_speed(previous, target, 0.0);
  EXPECT_DOUBLE_EQ(limited[0], 16.0);
  EXPECT_DOUBLE_EQ(limited[1], -16.0);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
