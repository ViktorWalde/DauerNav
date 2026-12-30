#pragma once

#include "dauernav_core/geometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/time.hpp"

#include <string_view>

namespace dauernav_vehicle {

// Converts a ROS 2 Twist message into a dauernav_core Twist2D domain value.
[[nodiscard]] dauernav_core::Twist2D
twist_from_ros_msg(const geometry_msgs::msg::Twist& msg) noexcept;

// Builds a ROS 2 Odometry message from SE(2) pose, body-frame twist, stamp, and frame IDs.
[[nodiscard]] nav_msgs::msg::Odometry odometry_to_ros_msg(const dauernav_core::Pose2D& pose,
                                                          dauernav_core::Twist2D twist,
                                                          const rclcpp::Time& stamp,
                                                          std::string_view odom_frame_id,
                                                          std::string_view base_frame_id);

} // namespace dauernav_vehicle
