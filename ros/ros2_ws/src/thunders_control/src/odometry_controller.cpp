// Copyright 2024 Thunders Robotic Team
//
// Odometry controller: integrates measured wheel speeds (MotorStatus from the
// firmware telemetry) into a nav_msgs/Odometry + TF odom->base_link. The yaw
// is fused with the firmware IMU heading when fresh (complementary style:
// IMU yaw is authoritative, wheel-integrated yaw fills the gaps).

#include <array>
#include <cmath>
#include <memory>
#include <utility>

#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "thunders_interfaces/msg/motor_status.hpp"
#include "thunders_interfaces/srv/reset_odometry.hpp"

#include "thunders_control/diff_drive_controller.hpp"

namespace thunders_control
{

namespace
{

geometry_msgs::msg::Quaternion yaw_to_quat(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

double wrap_angle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

}  // namespace

class OdometryController : public rclcpp::Node
{
public:
  explicit OdometryController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("odometry_controller", options)
  {
    declare_parameter<double>("rate_hz", 50.0);
    declare_parameter<bool>("publish_tf", true);
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("drive_geometry", "omni_x");
    declare_parameter<double>("wheel_radius", 0.04);
    declare_parameter<double>("half_wheelbase_x", 0.15);
    declare_parameter<double>("half_wheelbase_y", 0.15);
    declare_parameter<double>("imu_timeout_sec", 0.3);

    rate_hz_ = get_parameter("rate_hz").as_double();
    publish_tf_ = get_parameter("publish_tf").as_bool();
    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    imu_timeout_ = get_parameter("imu_timeout_sec").as_double();

    DriveParams params;
    const auto geometry = get_parameter("drive_geometry").as_string();
    params.geometry = (geometry == "differential") ? DriveGeometry::DIFFERENTIAL
                                                   : DriveGeometry::OMNI_X;
    params.wheel_radius = get_parameter("wheel_radius").as_double();
    params.half_wheelbase_x = get_parameter("half_wheelbase_x").as_double();
    params.half_wheelbase_y = get_parameter("half_wheelbase_y").as_double();
    drive_.init(params);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 50);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    motor_sub_ = create_subscription<thunders_interfaces::msg::MotorStatus>(
      "motor_status", 20,
      [this](const thunders_interfaces::msg::MotorStatus::SharedPtr msg) {
        on_motor_status(msg);
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "hardware/imu_raw", 20,
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) {on_imu(msg);});

    reset_srv_ = create_service<thunders_interfaces::srv::ResetOdometry>(
      "reset_odometry",
      [this](
        const std::shared_ptr<thunders_interfaces::srv::ResetOdometry::Request> request,
        std::shared_ptr<thunders_interfaces::srv::ResetOdometry::Response> response) {
        x_ = request->x;
        y_ = request->y;
        yaw_ = wrap_angle(request->yaw);
        have_last_stamp_ = false;
        response->success = true;
        response->message = "odometry reset";
        RCLCPP_INFO(get_logger(), "odometry reset to (%.3f, %.3f, %.3f)", x_, y_, yaw_);
      });

    last_publish_ = now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz_),
      [this]() {publish_loop();});
    RCLCPP_INFO(get_logger(), "odometry_controller: %.1f Hz, frame %s->%s",
                rate_hz_, odom_frame_.c_str(), base_frame_.c_str());
  }

private:
  void on_motor_status(const thunders_interfaces::msg::MotorStatus::SharedPtr msg)
  {
    last_wheels_ = {msg->wheel_velocity[0], msg->wheel_velocity[1],
                    msg->wheel_velocity[2], msg->wheel_velocity[3]};
    have_wheels_ = true;
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    // Firmware TLM_IMU yaw is an absolute heading (complementary filter).
    const double qz = msg->orientation.z;
    const double qw = msg->orientation.w;
    imu_yaw_ = std::atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz);
    imu_stamp_ = msg->header.stamp;
    have_imu_ = true;
  }

  void publish_loop()
  {
    const rclcpp::Time stamp = now();
    if (!have_last_stamp_) {
      last_publish_ = stamp;
      have_last_stamp_ = true;
      return;
    }
    const double dt = (stamp - last_publish_).seconds();
    last_publish_ = stamp;
    if (dt <= 0.0 || dt > 0.5) {
      return;  // large gap (startup, sim time jump): skip this step
    }

    // Forward kinematics: measured wheel speeds -> body twist.
    double vx = 0.0;
    double vy = 0.0;
    double wz = 0.0;
    if (have_wheels_) {
      drive_.wheels_to_body(last_wheels_, vx, vy, wz);
    }

    // Integrate the pose (yaw authoritative from the IMU when fresh).
    const bool imu_fresh = have_imu_ &&
                           (stamp - rclcpp::Time(imu_stamp_)).seconds() < imu_timeout_;
    if (imu_fresh) {
      yaw_ = wrap_angle(imu_yaw_);
    } else {
      yaw_ = wrap_angle(yaw_ + wz * dt);
    }
    x_ += vx * std::cos(yaw_) * dt - vy * std::sin(yaw_) * dt;
    y_ += vx * std::sin(yaw_) * dt + vy * std::cos(yaw_) * dt;

    // Odometry message with a conservative covariance model.
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation = yaw_to_quat(yaw_);
    odom.pose.covariance[0] = 0.01;   // x
    odom.pose.covariance[7] = 0.01;   // y
    odom.pose.covariance[35] = 0.02;  // yaw
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.linear.y = vy;
    odom.twist.twist.angular.z = wz;
    odom.twist.covariance[0] = 0.01;
    odom.twist.covariance[7] = 0.01;
    odom.twist.covariance[35] = 0.02;
    odom_pub_->publish(odom);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = stamp;
      tf.header.frame_id = odom_frame_;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = x_;
      tf.transform.translation.y = y_;
      tf.transform.translation.z = 0.0;
      tf.transform.rotation = yaw_to_quat(yaw_);
      tf_broadcaster_->sendTransform(tf);
    }
  }

  // Parameters
  double rate_hz_{50.0};
  bool publish_tf_{true};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_link"};
  double imu_timeout_{0.3};

  DiffDriveController drive_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<thunders_interfaces::msg::MotorStatus>::SharedPtr motor_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Service<thunders_interfaces::srv::ResetOdometry>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;

  // State
  std::array<double, 4> last_wheels_{0.0, 0.0, 0.0, 0.0};
  bool have_wheels_{false};
  bool have_imu_{false};
  bool have_last_stamp_{false};
  rclcpp::Time imu_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_publish_{0, 0, RCL_ROS_TIME};
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  double imu_yaw_{0.0};
};

}  // namespace thunders_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<thunders_control::OdometryController>());
  rclcpp::shutdown();
  return 0;
}
