#include "dauernav_vehicle/odometry_converter.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <numbers>

namespace {

TEST(OdometryConverterTest, ConvertsRosTwistToDomainTwist) {
  geometry_msgs::msg::Twist msg{};
  msg.linear.x = 3.5;
  msg.angular.z = -0.25;

  const dauernav_core::Twist2D twist = dauernav_vehicle::twist_from_ros_msg(msg);
  EXPECT_DOUBLE_EQ(twist.linear_x_mps, 3.5);
  EXPECT_DOUBLE_EQ(twist.angular_z_rad_per_s, -0.25);
}

TEST(OdometryConverterTest, BuildsOdometryMessageWithPoseTwistAndFrames) {
  const dauernav_core::Pose2D pose{.x_m = 4.0, .y_m = -2.0, .yaw_rad = 0.5 * std::numbers::pi};
  const dauernav_core::Twist2D twist{.linear_x_mps = 1.5, .angular_z_rad_per_s = 0.3};
  const rclcpp::Time stamp(42, 500, RCL_ROS_TIME);

  const nav_msgs::msg::Odometry odom =
      dauernav_vehicle::odometry_to_ros_msg(pose, twist, stamp, "odom", "base_link");

  EXPECT_EQ(odom.header.frame_id, "odom");
  EXPECT_EQ(odom.child_frame_id, "base_link");
  EXPECT_EQ(odom.header.stamp.sec, 42);
  EXPECT_EQ(odom.header.stamp.nanosec, 500U);
  EXPECT_DOUBLE_EQ(odom.pose.pose.position.x, 4.0);
  EXPECT_DOUBLE_EQ(odom.pose.pose.position.y, -2.0);
  EXPECT_DOUBLE_EQ(odom.pose.pose.position.z, 0.0);
  EXPECT_NEAR(odom.pose.pose.orientation.z, std::sin(0.25 * std::numbers::pi), 1e-9);
  EXPECT_NEAR(odom.pose.pose.orientation.w, std::cos(0.25 * std::numbers::pi), 1e-9);
  EXPECT_DOUBLE_EQ(odom.twist.twist.linear.x, 1.5);
  EXPECT_DOUBLE_EQ(odom.twist.twist.angular.z, 0.3);
}

} // namespace
