#include "dauernav_vehicle/kinematics_node.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <chrono>
#include <stdexcept>
#include <string>

namespace dauernav_vehicle {

KinematicsNode::KinematicsNode(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("dauernav_kinematics", options) {
  declare_parameter<double>("wheelbase_m", 2.4);
  declare_parameter<double>("track_width_m", 1.6);
  declare_parameter<double>("max_steering_angle_rad", 0.55);
  declare_parameter<double>("max_linear_speed_mps", 6.0);
  declare_parameter<double>("max_steering_rate_rad_per_s", 0.8);
  declare_parameter<double>("update_rate_hz", 50.0);
  declare_parameter<std::string>("odom_frame_id", "odom");
  declare_parameter<std::string>("base_frame_id", "base_link");
}

KinematicsNode::CallbackReturn
KinematicsNode::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
  dauernav_core::AckermannParams params{};
  params.wheelbase_m = get_parameter("wheelbase_m").as_double();
  params.track_width_m = get_parameter("track_width_m").as_double();
  params.max_steering_angle_rad = get_parameter("max_steering_angle_rad").as_double();
  params.max_linear_speed_mps = get_parameter("max_linear_speed_mps").as_double();
  params.max_steering_rate_rad_per_s = get_parameter("max_steering_rate_rad_per_s").as_double();

  update_rate_hz_ = get_parameter("update_rate_hz").as_double();
  odom_frame_id_ = get_parameter("odom_frame_id").as_string();
  base_frame_id_ = get_parameter("base_frame_id").as_string();

  if (update_rate_hz_ <= 0.0) {
    RCLCPP_ERROR(get_logger(), "Parametro update_rate_hz deve ser positivo.");
    return CallbackReturn::FAILURE;
  }

  try {
    model_.emplace(params);
  } catch (const std::invalid_argument& ex) {
    RCLCPP_ERROR(get_logger(), "Parametros Ackermann invalidos: %s", ex.what());
    model_.reset();
    return CallbackReturn::FAILURE;
  }

  pose_ = dauernav_core::Pose2D{};
  target_twist_ = dauernav_core::Twist2D{};
  current_command_ = dauernav_core::AckermannCommand{};

  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::QoS(10));
  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::Twist& msg) { on_cmd_vel(msg); });

  return CallbackReturn::SUCCESS;
}

KinematicsNode::CallbackReturn
KinematicsNode::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!model_.has_value() || !odom_pub_) {
    return CallbackReturn::FAILURE;
  }

  odom_pub_->on_activate();

  const double dt_s = 1.0 / update_rate_hz_;
  const auto period =
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(dt_s));
  timer_ = create_wall_timer(period, [this, dt_s]() { step(dt_s, now()); });

  return CallbackReturn::SUCCESS;
}

KinematicsNode::CallbackReturn
KinematicsNode::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
  timer_.reset();
  if (odom_pub_) {
    odom_pub_->on_deactivate();
  }
  return CallbackReturn::SUCCESS;
}

KinematicsNode::CallbackReturn
KinematicsNode::on_cleanup(const rclcpp_lifecycle::State& /*previous_state*/) {
  timer_.reset();
  cmd_vel_sub_.reset();
  odom_pub_.reset();
  model_.reset();
  return CallbackReturn::SUCCESS;
}

KinematicsNode::CallbackReturn
KinematicsNode::on_shutdown(const rclcpp_lifecycle::State& /*previous_state*/) {
  timer_.reset();
  cmd_vel_sub_.reset();
  odom_pub_.reset();
  model_.reset();
  return CallbackReturn::SUCCESS;
}

void KinematicsNode::set_target_twist(dauernav_core::Twist2D twist) noexcept {
  target_twist_ = twist;
}

void KinematicsNode::step(double dt_s, const rclcpp::Time& stamp) {
  if (!model_.has_value() || !odom_pub_ || !odom_pub_->is_activated()) {
    return;
  }

  const dauernav_core::AckermannCommand desired = model_->command_from_twist(target_twist_);
  current_command_ = model_->apply_rate_limit(current_command_, desired, dt_s);
  pose_ = model_->integrate_pose_midpoint(pose_, current_command_, dt_s);

  const dauernav_core::Twist2D realized_twist = model_->twist_from_command(current_command_);
  publish_odometry(stamp, realized_twist);
}

void KinematicsNode::on_cmd_vel(const geometry_msgs::msg::Twist& msg) {
  set_target_twist(dauernav_core::Twist2D{
      .linear_x_mps = msg.linear.x,
      .angular_z_rad_per_s = msg.angular.z,
  });
}

void KinematicsNode::publish_odometry(const rclcpp::Time& stamp, dauernav_core::Twist2D twist) {
  nav_msgs::msg::Odometry msg{};
  msg.header.stamp = stamp;
  msg.header.frame_id = odom_frame_id_;
  msg.child_frame_id = base_frame_id_;

  msg.pose.pose.position.x = pose_.x_m;
  msg.pose.pose.position.y = pose_.y_m;
  msg.pose.pose.position.z = 0.0;

  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, pose_.yaw_rad);
  msg.pose.pose.orientation = tf2::toMsg(orientation);

  msg.twist.twist.linear.x = twist.linear_x_mps;
  msg.twist.twist.angular.z = twist.angular_z_rad_per_s;

  odom_pub_->publish(msg);
}

} // namespace dauernav_vehicle
