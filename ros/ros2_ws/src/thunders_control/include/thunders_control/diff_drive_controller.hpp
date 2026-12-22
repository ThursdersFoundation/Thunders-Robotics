// Copyright 2024 Thunders Robotic Team
//
// Pure drive kinematics for the Thunders omni-X platform.
// No ROS dependencies: the class is unit-testable on a host and shared by
// the velocity and odometry controllers.

#ifndef THUNDERS_CONTROL__DIFF_DRIVE_CONTROLLER_HPP_
#define THUNDERS_CONTROL__DIFF_DRIVE_CONTROLLER_HPP_

#include <array>
#include <cstdint>

namespace thunders_control
{

/// Supported drive geometries.
enum class DriveGeometry : std::uint8_t
{
  DIFFERENTIAL = 0,
  OMNI_X = 1
};

/// Physical drive parameters (defaults mirror firmware Core/Inc/motor_control.h).
struct DriveParams
{
  DriveGeometry geometry{DriveGeometry::OMNI_X};
  double wheel_radius{0.04};      ///< m, 80 mm omni wheels
  double half_wheelbase_x{0.15};  ///< m, Lx (half distance along x)
  double half_wheelbase_y{0.15};  ///< m, Ly (half distance along y), L = Lx + Ly = 0.3
  double max_wheel_speed{16.0};   ///< rad/s hard clamp per wheel
};

/// Wheel order on every API: FL, FR, RL, RR (indices 0..3), matching the
/// firmware MotorControl module.
class DiffDriveController
{
public:
  /// Store parameters (validated and clamped to sane values).
  void init(const DriveParams & params);

  /// Inverse kinematics: body twist -> wheel angular speeds [rad/s].
  void body_to_wheels(
    double vx, double vy, double wz,
    std::array<double, 4> & wheels) const;

  /// Forward kinematics: wheel angular speeds [rad/s] -> body twist.
  void wheels_to_body(
    const std::array<double, 4> & wheels,
    double & vx, double & vy, double & wz) const;

  /// Clamp the target to +-max_wheel_speed and slew-rate limit each wheel
  /// toward it (max_step in rad/s). Returns the limited wheel speeds.
  std::array<double, 4> limit_wheel_speed(
    const std::array<double, 4> & previous,
    const std::array<double, 4> & target,
    double max_step) const;

  const DriveParams & params() const {return params_;}

private:
  DriveParams params_;
  double omni_s_{0.0};   ///< 1/sqrt(2), cached
  double omni_l_{0.0};   ///< Lx + Ly, cached
};

}  // namespace thunders_control

#endif  // THUNDERS_CONTROL__DIFF_DRIVE_CONTROLLER_HPP_
