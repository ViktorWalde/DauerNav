#pragma once

#include "dauernav_core/ackermann_kinematics.hpp"
#include "dauernav_core/ackermann_params.hpp"
#include "dauernav_core/geometry.hpp"
#include "dauernav_core/pose_integrator.hpp"
#include "dauernav_core/steering_rate_limiter.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

#include <memory>
#include <optional>
#include <string>

namespace dauernav_vehicle {

// ROS 2 LifecycleNode orchestrator coupling cmd_vel/odom topics to pure dauernav_core primitives.
class KinematicsNode : public rclcpp_lifecycle::LifecycleNode {
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit KinematicsNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                          std::unique_ptr<dauernav_core::PoseIntegrator> integrator = nullptr);

  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;

  // Deterministically advances kinematic state by dt_s and publishes odometry while active.
  void step(double dt_s, const rclcpp::Time& stamp);

  void set_target_twist(dauernav_core::Twist2D twist) noexcept;

  [[nodiscard]] dauernav_core::Pose2D current_pose() const noexcept { return pose_; }
  [[nodiscard]] dauernav_core::AckermannCommand current_command() const noexcept {
    return current_command_;
  }

private:
  void on_cmd_vel(const geometry_msgs::msg::Twist& msg);
  void reset_runtime_resources() noexcept;

  std::unique_ptr<dauernav_core::PoseIntegrator> integrator_;
  std::optional<dauernav_core::AckermannKinematics> kinematics_;
  std::optional<dauernav_core::SteeringRateLimiter> rate_limiter_;
  dauernav_core::Pose2D pose_{};
  dauernav_core::Twist2D target_twist_{};
  dauernav_core::AckermannCommand current_command_{};
  std::string odom_frame_id_{"odom"};
  std::string base_frame_id_{"base_link"};
  double update_rate_hz_{50.0};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace dauernav_vehicle
