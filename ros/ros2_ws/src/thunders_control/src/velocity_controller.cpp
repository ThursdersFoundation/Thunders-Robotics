// Copyright 2024 Thunders Robotic Team
//
// Velocity controller node implementation. The firmware runs the 1 kHz wheel
// PID loops; this node only shapes the body-velocity setpoint (acceleration
// limits, velocity clamps, 0.5 s command timeout, emergency stop) and hands
// it to the hardware bridges as a MotorCommand.

#include "thunders_control/velocity_controller.hpp"

#include <cmath>
#include <utility>

namespace thunders_control
{

namespace
{

double clamp(double value, double limit)
{
  if (!std::isfinite(value)) {
    return 0.0;
  }
  return std::max(-limit, std::min(limit, value));
}

double ramp(double current, double target, double accel, double dt)
{
  const double max_delta = accel * dt;
  const double delta = std::clamp(target - current, -max_delta, max_delta);
  return current + delta;
}

}  // namespace

VelocityController::VelocityController(const rclcpp::NodeOptions & options)
: Node("velocity_controller", options)
{
  declare_parameter<double>("rate_hz", rate_hz_);
  declare_parameter<double>("max_linear_velocity", max_linear_);
  declare_parameter<double>("max_angular_velocity", max_angular_);
  declare_parameter<double>("linear_accel", linear_accel_);
  declare_parameter<double>("angular_accel", angular_accel_);
  declare_parameter<double>("cmd_timeout_sec", cmd_timeout_);
  declare_parameter<std::string>("drive_geometry", "omni_x");
  declare_parameter<double>("wheel_radius", 0.04);
  declare_parameter<double>("half_wheelbase_x", 0.15);
  declare_parameter<double>("half_wheelbase_y", 0.15);

  rate_hz_ = get_parameter("rate_hz").as_double();
  max_linear_ = get_parameter("max_linear_velocity").as_double();
  max_angular_ = get_parameter("max_angular_velocity").as_double();
  linear_accel_ = get_parameter("linear_accel").as_double();
  angular_accel_ = get_parameter("angular_accel").as_double();
  cmd_timeout_ = get_parameter("cmd_timeout_sec").as_double();

  DriveParams params;
  const auto geometry = get_parameter("drive_geometry").as_string();
  params.geometry = (geometry == "differential") ? DriveGeometry::DIFFERENTIAL
                                                 : DriveGeometry::OMNI_X;
  params.wheel_radius = get_parameter("wheel_radius").as_double();
  params.half_wheelbase_x = get_parameter("half_wheelbase_x").as_double();
  params.half_wheelbase_y = get_parameter("half_wheelbase_y").as_double();
  drive_.init(params);

  cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 10,
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) {on_cmd_vel(msg);});
  estop_sub_ = create_subscription<std_msgs::msg::Bool>(
    "estop", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {on_estop(msg);});

  cmd_pub_ = create_publisher<thunders_interfaces::msg::MotorCommand>(
    "motor_command", 10);

  const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() {on_timer();});

  RCLCPP_INFO(
    get_logger(),
    "velocity_controller: %.1f Hz, max %.2f m/s / %.2f rad/s, accel %.1f / %.1f",
    rate_hz_, max_linear_, max_angular_, linear_accel_, angular_accel_);
}

void VelocityController::on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  target_ = *msg;
  target_.linear.x = clamp(msg->linear.x, max_linear_);
  target_.linear.y = clamp(msg->linear.y, max_linear_);
  target_.angular.z = clamp(msg->angular.z, max_angular_);
  last_cmd_time_ = now();
  have_target_ = true;
}

void VelocityController::on_estop(const std_msgs::msg::Bool::SharedPtr msg)
{
  estop_ = msg->data;
  if (estop_) {
    RCLCPP_WARN(get_logger(), "emergency stop: zeroing the command");
  }
}

void VelocityController::on_timer()
{
  const double dt = 1.0 / rate_hz_;

  // Command timeout: drive the target to zero when /cmd_vel goes silent.
  if (have_target_ && (now() - last_cmd_time_).seconds() > cmd_timeout_) {
    target_ = geometry_msgs::msg::Twist{};
    have_target_ = false;
  }

  out_lin_x_ = ramp(out_lin_x_, target_.linear.x, linear_accel_, dt);
  out_lin_y_ = ramp(out_lin_y_, target_.linear.y, linear_accel_, dt);
  out_ang_z_ = ramp(out_ang_z_, target_.angular.z, angular_accel_, dt);

  // Snap to zero to avoid an endless tail from floating point creep.
  if (std::abs(out_lin_x_) < 1e-4 && std::abs(target_.linear.x) < 1e-4) {
    out_lin_x_ = 0.0;
  }

  thunders_interfaces::msg::MotorCommand cmd;
  cmd.header.stamp = now();
  cmd.header.frame_id = "base_link";
  cmd.mode = thunders_interfaces::msg::MotorCommand::MODE_BODY_VELOCITY;
  cmd.body_velocity = {out_lin_x_, out_lin_y_, out_ang_z_};
  cmd.enable = !estop_;
  cmd_pub_->publish(cmd);
}

}  // namespace thunders_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<thunders_control::VelocityController>());
  rclcpp::shutdown();
  return 0;
}
