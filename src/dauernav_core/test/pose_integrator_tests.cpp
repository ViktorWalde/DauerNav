#include "dauernav_core/ackermann_kinematics.hpp"
#include "dauernav_core/ackermann_params.hpp"
#include "dauernav_core/geometry.hpp"
#include "dauernav_core/pose_integrator.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <numbers>
#include <stdexcept>

namespace {

using dauernav_core::AckermannCommand;
using dauernav_core::AckermannKinematics;
using dauernav_core::AckermannParams;
using dauernav_core::EulerPoseIntegrator;
using dauernav_core::MidpointPoseIntegrator;
using dauernav_core::Pose2D;
using dauernav_core::PoseIntegrator;
using dauernav_core::Twist2D;

Pose2D integrate_quarter_circle(const PoseIntegrator& integrator, Twist2D twist, int steps) {
  const double total_time = (0.5 * std::numbers::pi) / twist.angular_z_rad_per_s;
  const double dt = total_time / static_cast<double>(steps);

  Pose2D pose{};
  for (int i = 0; i < steps; ++i) {
    pose = integrator.integrate(pose, twist, dt);
  }
  return pose;
}

TEST(PoseIntegratorTest, MidpointTracksAnalyticalCircleMoreAccuratelyThanEuler) {
  const AckermannParams params{
      .wheelbase_m = 2.4,
      .track_width_m = 1.6,
      .max_steering_angle_rad = 0.55,
      .max_linear_speed_mps = 6.0,
      .max_steering_rate_rad_per_s = 0.8,
  };
  const AckermannKinematics kinematics(params);
  const AckermannCommand cmd{.linear_velocity_mps = 2.0, .steering_angle_rad = 0.3};
  const Twist2D twist = kinematics.twist_from_command(cmd);
  const double radius = params.wheelbase_m / std::tan(cmd.steering_angle_rad);

  const EulerPoseIntegrator euler;
  const MidpointPoseIntegrator midpoint;

  constexpr int steps = 100;
  const Pose2D euler_pose = integrate_quarter_circle(euler, twist, steps);
  const Pose2D midpoint_pose = integrate_quarter_circle(midpoint, twist, steps);

  // Quarter circle to the left from origin lands at (R, R, pi/2).
  EXPECT_NEAR(midpoint_pose.x_m, radius, 1e-3);
  EXPECT_NEAR(midpoint_pose.y_m, radius, 1e-3);
  EXPECT_NEAR(midpoint_pose.yaw_rad, 0.5 * std::numbers::pi, 1e-6);

  const double euler_err = std::hypot(euler_pose.x_m - radius, euler_pose.y_m - radius);
  const double midpoint_err = std::hypot(midpoint_pose.x_m - radius, midpoint_pose.y_m - radius);
  EXPECT_LT(midpoint_err, euler_err);

  EXPECT_THROW((void)euler.integrate(euler_pose, twist, -0.01), std::invalid_argument);
  EXPECT_THROW((void)midpoint.integrate(midpoint_pose, twist, -0.01), std::invalid_argument);
}

} // namespace
