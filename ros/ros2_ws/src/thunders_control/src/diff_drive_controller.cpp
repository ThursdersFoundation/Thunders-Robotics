// Copyright 2024 Thunders Robotic Team
//
// Implementation of the Thunders drive kinematics. The omni-X equations are
// an exact mirror of firmware Core/Src/motor_control.c:
//   FL = (vx + vy + wz*L) * s
//   FR = (vx - vy - wz*L) * s
//   RL = (vx - vy + wz*L) * s
//   RR = (vx + vy - wz*L) * s
// with s = 1/sqrt(2) and L = Lx + Ly, expressed in wheel linear speed (m/s)
// and divided by the wheel radius to obtain angular speed (rad/s).

#include "thunders_control/diff_drive_controller.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace thunders_control
{

void DiffDriveController::init(const DriveParams & params)
{
  params_ = params;
  if (params_.wheel_radius <= 0.0) {
    params_.wheel_radius = 0.04;
  }
  if (params_.half_wheelbase_x <= 0.0) {
    params_.half_wheelbase_x = 0.15;
  }
  if (params_.half_wheelbase_y <= 0.0) {
    params_.half_wheelbase_y = 0.15;
  }
  if (params_.max_wheel_speed <= 0.0) {
    params_.max_wheel_speed = 16.0;
  }
  omni_s_ = 1.0 / std::sqrt(2.0);
  omni_l_ = params_.half_wheelbase_x + params_.half_wheelbase_y;
}

void DiffDriveController::body_to_wheels(
  double vx, double vy, double wz,
  std::array<double, 4> & wheels) const
{
  if (params_.geometry == DriveGeometry::OMNI_X) {
    // Wheel linear speeds (m/s), firmware omni-X convention.
    const double v_fl = (vx + vy + wz * omni_l_) * omni_s_;
    const double v_fr = (vx - vy - wz * omni_l_) * omni_s_;
    const double v_rl = (vx - vy + wz * omni_l_) * omni_s_;
    const double v_rr = (vx + vy - wz * omni_l_) * omni_s_;
    wheels = {v_fl / params_.wheel_radius, v_fr / params_.wheel_radius,
              v_rl / params_.wheel_radius, v_rr / params_.wheel_radius};
  } else {
    // Differential: wheel separation along x is 2 * half_wheelbase_x.
    const double v_left = vx - wz * params_.half_wheelbase_x;
    const double v_right = vx + wz * params_.half_wheelbase_x;
    const double left = v_left / params_.wheel_radius;
    const double right = v_right / params_.wheel_radius;
    wheels = {left, right, left, right};  // FL, FR, RL, RR
  }
}

void DiffDriveController::wheels_to_body(
  const std::array<double, 4> & wheels,
  double & vx, double & vy, double & wz) const
{
  // Convert angular speeds (rad/s) back to wheel linear speeds (m/s).
  const double fl = wheels[0] * params_.wheel_radius;
  const double fr = wheels[1] * params_.wheel_radius;
  const double rl = wheels[2] * params_.wheel_radius;
  const double rr = wheels[3] * params_.wheel_radius;

  if (params_.geometry == DriveGeometry::OMNI_X) {
    vx = (fl + fr + rl + rr) * omni_s_ / 2.0;
    vy = (fl - fr - rl + rr) * omni_s_ / 2.0;
    wz = (fl - fr + rl - rr) * omni_s_ / (2.0 * omni_l_);
  } else {
    vx = (fl + fr) / 2.0;
    vy = 0.0;
    wz = (fr - fl) / (2.0 * params_.half_wheelbase_x);
  }
}

std::array<double, 4> DiffDriveController::limit_wheel_speed(
  const std::array<double, 4> & previous,
  const std::array<double, 4> & target,
  double max_step) const
{
  std::array<double, 4> limited{};
  for (std::size_t i = 0; i < 4; ++i) {
    double goal = std::clamp(target[i], -params_.max_wheel_speed,
                             params_.max_wheel_speed);
    if (max_step > 0.0) {
      goal = std::clamp(goal, previous[i] - max_step, previous[i] + max_step);
    }
    limited[i] = goal;
  }
  return limited;
}

}  // namespace thunders_control
