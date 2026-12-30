#include "dauernav_core/ackermann_kinematics.hpp"
#include "dauernav_core/ackermann_params.hpp"
#include "dauernav_core/geometry.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <numbers>
#include <stdexcept>

namespace {

using dauernav_core::AckermannCommand;
using dauernav_core::AckermannKinematics;
using dauernav_core::AckermannParams;
using dauernav_core::Twist2D;
using dauernav_core::WheelSteeringAngles;

constexpr double tolerance = 1e-9;

AckermannParams default_tractor_params() {
  return AckermannParams{
      .wheelbase_m = 2.4,
      .track_width_m = 1.6,
      .max_steering_angle_rad = 0.55,
      .max_linear_speed_mps = 6.0,
      .max_steering_rate_rad_per_s = 0.8,
  };
}

TEST(AckermannParamsTest, RejectsInvalidPhysicalParameters) {
  AckermannParams bad = default_tractor_params();
  bad.wheelbase_m = 0.0;
  EXPECT_THROW((void)AckermannKinematics(bad), std::invalid_argument);

  bad = default_tractor_params();
  bad.track_width_m = -1.0;
  EXPECT_THROW((void)AckermannKinematics(bad), std::invalid_argument);

  bad = default_tractor_params();
  bad.max_steering_angle_rad = 0.5 * std::numbers::pi;
  EXPECT_THROW((void)AckermannKinematics(bad), std::invalid_argument);

  // Minimum turning radius smaller than half the track width is physically invalid.
  bad = default_tractor_params();
  bad.wheelbase_m = 0.5;
  bad.track_width_m = 2.0;
  bad.max_steering_angle_rad = 1.2;
  EXPECT_THROW((void)AckermannKinematics(bad), std::invalid_argument);
}

TEST(AckermannKinematicsTest, TurningRadiusAndCurvatureMatchAnalyticalFormula) {
  const AckermannParams params = default_tractor_params();
  const AckermannKinematics kinematics(params);

  const double expected_radius = params.wheelbase_m / std::tan(params.max_steering_angle_rad);
  EXPECT_NEAR(kinematics.min_turning_radius_m(), expected_radius, tolerance);
  EXPECT_NEAR(kinematics.max_curvature_inv_m(), 1.0 / expected_radius, tolerance);
}

TEST(AckermannKinematicsTest, WheelAnglesSatisfyAckermannGeometryCondition) {
  const AckermannParams params = default_tractor_params();
  const AckermannKinematics kinematics(params);

  const WheelSteeringAngles straight = kinematics.wheel_angles(0.0);
  EXPECT_DOUBLE_EQ(straight.left_rad, 0.0);
  EXPECT_DOUBLE_EQ(straight.right_rad, 0.0);

  // Left turn: inner left wheel steers sharper than outer right wheel.
  const WheelSteeringAngles left_turn = kinematics.wheel_angles(0.35);
  EXPECT_GT(left_turn.left_rad, 0.35);
  EXPECT_LT(left_turn.right_rad, 0.35);
  const double cot_diff_left =
      (1.0 / std::tan(left_turn.right_rad)) - (1.0 / std::tan(left_turn.left_rad));
  EXPECT_NEAR(cot_diff_left, params.track_width_m / params.wheelbase_m, tolerance);

  // Right turn mirrors the steering angles with opposite signs.
  const WheelSteeringAngles right_turn = kinematics.wheel_angles(-0.35);
  EXPECT_NEAR(right_turn.left_rad, -left_turn.right_rad, tolerance);
  EXPECT_NEAR(right_turn.right_rad, -left_turn.left_rad, tolerance);
}

TEST(AckermannKinematicsTest, TwistRoundTripAndSaturation) {
  const AckermannKinematics kinematics(default_tractor_params());

  const AckermannCommand cmd{.linear_velocity_mps = 2.5, .steering_angle_rad = 0.25};
  const Twist2D twist = kinematics.twist_from_command(cmd);
  const AckermannCommand recovered = kinematics.command_from_twist(twist);
  EXPECT_NEAR(recovered.linear_velocity_mps, cmd.linear_velocity_mps, tolerance);
  EXPECT_NEAR(recovered.steering_angle_rad, cmd.steering_angle_rad, tolerance);

  // Reverse motion preserves the (v, omega) <-> (v, delta) mapping.
  const AckermannCommand rev_cmd{.linear_velocity_mps = -1.5, .steering_angle_rad = 0.3};
  const AckermannCommand rev_recovered =
      kinematics.command_from_twist(kinematics.twist_from_command(rev_cmd));
  EXPECT_NEAR(rev_recovered.linear_velocity_mps, rev_cmd.linear_velocity_mps, tolerance);
  EXPECT_NEAR(rev_recovered.steering_angle_rad, rev_cmd.steering_angle_rad, tolerance);

  // Extreme yaw rate saturates at the maximum steering angle.
  const AckermannCommand saturated =
      kinematics.command_from_twist(Twist2D{.linear_x_mps = 2.0, .angular_z_rad_per_s = 100.0});
  EXPECT_NEAR(saturated.steering_angle_rad, default_tractor_params().max_steering_angle_rad,
              tolerance);

  // Stationary vehicle cannot steer from pure yaw rate (non-holonomic constraint).
  const AckermannCommand stopped =
      kinematics.command_from_twist(Twist2D{.linear_x_mps = 0.0, .angular_z_rad_per_s = 1.0});
  EXPECT_DOUBLE_EQ(stopped.linear_velocity_mps, 0.0);
  EXPECT_DOUBLE_EQ(stopped.steering_angle_rad, 0.0);
}

} // namespace
