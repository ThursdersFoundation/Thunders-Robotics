// Copyright 2024 Thunders Robotic Team
//
// Velocity controller node: ramps /cmd_vel with acceleration limits and a
// command timeout, then publishes thunders_interfaces/MotorCommand in the
// body-velocity mode for the hardware bridges.

#ifndef THUNDERS_CONTROL__VELOCITY_CONTROLLER_HPP_
#define THUNDERS_CONTROL__VELOCITY_CONTROLLER_HPP_

#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "thunders_interfaces/msg/motor_command.hpp"

#include "thunders_control/diff_drive_controller.hpp"

namespace thunders_control
{

class VelocityController : public rclcpp::Node
{
public:
  explicit VelocityController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void on_estop(const std_msgs::msg::Bool::SharedPtr msg);
  void on_timer();

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Publisher<thunders_interfaces::msg::MotorCommand>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  DiffDriveController drive_;

  // Parameters
  double rate_hz_{50.0};
  double max_linear_{0.8};     // m/s
  double max_angular_{1.5};    // rad/s
  double linear_accel_{2.0};   // m/s^2
  double angular_accel_{6.0};  // rad/s^2
  double cmd_timeout_{0.5};    // s

  // Ramp state
  double out_lin_x_{0.0};
  double out_lin_y_{0.0};
  double out_ang_z_{0.0};
  geometry_msgs::msg::Twist target_;
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  bool estop_{false};
  bool have_target_{false};
};

}  // namespace thunders_control

#endif  // THUNDERS_CONTROL__VELOCITY_CONTROLLER_HPP_
