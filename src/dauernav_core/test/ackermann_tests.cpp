#include "dauernav_core/ackermann.hpp"
#include "dauernav_core/geometry.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace {

using dauernav_core::AckermannCommand;
using dauernav_core::AckermannModel;
using dauernav_core::AckermannParams;
using dauernav_core::normalize_angle;
using dauernav_core::Pose2D;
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

TEST(GeometryTest, NormalizesAnglesIntoHalfOpenRange) {
  EXPECT_NEAR(normalize_angle(0.0), 0.0, tolerance);
  EXPECT_NEAR(normalize_angle(std::numbers::pi), std::numbers::pi, tolerance);
  EXPECT_NEAR(normalize_angle(-std::numbers::pi), std::numbers::pi, tolerance);
  EXPECT_NEAR(normalize_angle(3.0 * std::numbers::pi), std::numbers::pi, tolerance);
  EXPECT_NEAR(normalize_angle(-2.5 * std::numbers::pi), -0.5 * std::numbers::pi, tolerance);
  EXPECT_NEAR(normalize_angle(std::numeric_limits<double>::quiet_NaN()), 0.0, tolerance);
}

TEST(AckermannParamsTest, RejectsInvalidPhysicalParameters) {
  AckermannParams bad = default_tractor_params();
  bad.wheelbase_m = 0.0;
  EXPECT_THROW((void)AckermannModel(bad), std::invalid_argument);

  bad = default_tractor_params();
  bad.track_width_m = -1.0;
  EXPECT_THROW((void)AckermannModel(bad), std::invalid_argument);

  bad = default_tractor_params();
  bad.max_steering_angle_rad = 0.5 * std::numbers::pi;
  EXPECT_THROW((void)AckermannModel(bad), std::invalid_argument);

  // Raio minimo de giro menor que metade da bitola e fisicamente invalido.
  bad = default_tractor_params();
  bad.wheelbase_m = 0.5;
  bad.track_width_m = 2.0;
  bad.max_steering_angle_rad = 1.2;
  EXPECT_THROW((void)AckermannModel(bad), std::invalid_argument);
}

TEST(AckermannModelTest, TurningRadiusAndCurvatureMatchAnalyticalFormula) {
  const AckermannParams params = default_tractor_params();
  const AckermannModel model(params);

  const double expected_radius = params.wheelbase_m / std::tan(params.max_steering_angle_rad);
  EXPECT_NEAR(model.min_turning_radius_m(), expected_radius, tolerance);
  EXPECT_NEAR(model.max_curvature_inv_m(), 1.0 / expected_radius, tolerance);
}

TEST(AckermannModelTest, WheelAnglesSatisfyAckermannGeometryCondition) {
  const AckermannParams params = default_tractor_params();
  const AckermannModel model(params);

  const WheelSteeringAngles straight = model.wheel_angles(0.0);
  EXPECT_DOUBLE_EQ(straight.left_rad, 0.0);
  EXPECT_DOUBLE_EQ(straight.right_rad, 0.0);

  // Curva a esquerda: roda esquerda e interna e esterca mais que a direita.
  const WheelSteeringAngles left_turn = model.wheel_angles(0.35);
  EXPECT_GT(left_turn.left_rad, 0.35);
  EXPECT_LT(left_turn.right_rad, 0.35);
  const double cot_diff_left =
      (1.0 / std::tan(left_turn.right_rad)) - (1.0 / std::tan(left_turn.left_rad));
  EXPECT_NEAR(cot_diff_left, params.track_width_m / params.wheelbase_m, tolerance);

  // Curva a direita espelha os angulos com sinal oposto.
  const WheelSteeringAngles right_turn = model.wheel_angles(-0.35);
  EXPECT_NEAR(right_turn.left_rad, -left_turn.right_rad, tolerance);
  EXPECT_NEAR(right_turn.right_rad, -left_turn.left_rad, tolerance);
}

TEST(AckermannModelTest, TwistRoundTripAndSaturation) {
  const AckermannModel model(default_tractor_params());

  const AckermannCommand cmd{.linear_velocity_mps = 2.5, .steering_angle_rad = 0.25};
  const Twist2D twist = model.twist_from_command(cmd);
  const AckermannCommand recovered = model.command_from_twist(twist);
  EXPECT_NEAR(recovered.linear_velocity_mps, cmd.linear_velocity_mps, tolerance);
  EXPECT_NEAR(recovered.steering_angle_rad, cmd.steering_angle_rad, tolerance);

  // Re tambem preserva a relacao (v, omega) <-> (v, delta).
  const AckermannCommand rev_cmd{.linear_velocity_mps = -1.5, .steering_angle_rad = 0.3};
  const AckermannCommand rev_recovered =
      model.command_from_twist(model.twist_from_command(rev_cmd));
  EXPECT_NEAR(rev_recovered.linear_velocity_mps, rev_cmd.linear_velocity_mps, tolerance);
  EXPECT_NEAR(rev_recovered.steering_angle_rad, rev_cmd.steering_angle_rad, tolerance);

  // Velocidade angular extrema satura no angulo maximo de estercamento.
  const AckermannCommand saturated =
      model.command_from_twist(Twist2D{.linear_x_mps = 2.0, .angular_z_rad_per_s = 100.0});
  EXPECT_NEAR(saturated.steering_angle_rad, default_tractor_params().max_steering_angle_rad,
              tolerance);

  // Veiculo parado nao gera estercamento a partir de omega puro (restricao nao-holonomica).
  const AckermannCommand stopped =
      model.command_from_twist(Twist2D{.linear_x_mps = 0.0, .angular_z_rad_per_s = 1.0});
  EXPECT_DOUBLE_EQ(stopped.linear_velocity_mps, 0.0);
  EXPECT_DOUBLE_EQ(stopped.steering_angle_rad, 0.0);
}

TEST(AckermannModelTest, SteeringRateLimitCapsDeltaPerStep) {
  const AckermannModel model(default_tractor_params());
  const AckermannCommand prev{.linear_velocity_mps = 2.0, .steering_angle_rad = 0.0};
  const AckermannCommand target{.linear_velocity_mps = 2.0, .steering_angle_rad = 0.5};

  const AckermannCommand limited = model.apply_rate_limit(prev, target, 0.1);
  EXPECT_NEAR(limited.steering_angle_rad, 0.08, tolerance);
  EXPECT_THROW((void)model.apply_rate_limit(prev, target, -0.1), std::invalid_argument);
}

TEST(AckermannModelTest, MidpointIntegrationTracksAnalyticalCircle) {
  const AckermannModel model(default_tractor_params());
  const AckermannCommand cmd{.linear_velocity_mps = 2.0, .steering_angle_rad = 0.3};
  const double radius = default_tractor_params().wheelbase_m / std::tan(cmd.steering_angle_rad);
  const double omega = cmd.linear_velocity_mps / radius;

  // Integra um quarto de volta (pi/2) em 100 passos pequenos.
  const double total_time = (0.5 * std::numbers::pi) / omega;
  constexpr int steps = 100;
  const double dt = total_time / static_cast<double>(steps);

  Pose2D pose{};
  for (int i = 0; i < steps; ++i) {
    pose = model.integrate_pose_midpoint(pose, cmd, dt);
  }

  // Em um quarto de circulo a esquerda a partir da origem: (x, y, yaw) = (R, R, pi/2).
  EXPECT_NEAR(pose.x_m, radius, 1e-3);
  EXPECT_NEAR(pose.y_m, radius, 1e-3);
  EXPECT_NEAR(pose.yaw_rad, 0.5 * std::numbers::pi, 1e-6);

  EXPECT_THROW((void)model.integrate_pose_midpoint(pose, cmd, -0.01), std::invalid_argument);
}

} // namespace
