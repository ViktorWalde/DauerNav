#include "dauernav_vehicle/odometry_converter.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <string>

namespace dauernav_vehicle {

dauernav_core::Twist2D twist_from_ros_msg(const geometry_msgs::msg::Twist& msg) noexcept {
  return dauernav_core::Twist2D{
      .linear_x_mps = msg.linear.x,
      .angular_z_rad_per_s = msg.angular.z,
  };
}

nav_msgs::msg::Odometry odometry_to_ros_msg(const dauernav_core::Pose2D& pose,
                                            dauernav_core::Twist2D twist, const rclcpp::Time& stamp,
                                            std::string_view odom_frame_id,
                                            std::string_view base_frame_id) {
  nav_msgs::msg::Odometry msg{};
  msg.header.stamp = stamp;
  msg.header.frame_id = std::string(odom_frame_id);
  msg.child_frame_id = std::string(base_frame_id);

  msg.pose.pose.position.x = pose.x_m;
  msg.pose.pose.position.y = pose.y_m;
  msg.pose.pose.position.z = 0.0;

  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, pose.yaw_rad);
  msg.pose.pose.orientation = tf2::toMsg(orientation);

  msg.twist.twist.linear.x = twist.linear_x_mps;
  msg.twist.twist.angular.z = twist.angular_z_rad_per_s;

  return msg;
}

} // namespace dauernav_vehicle
