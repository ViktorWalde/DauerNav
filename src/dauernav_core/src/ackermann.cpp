#include "dauernav_core/ackermann.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace dauernav_core {

namespace {

constexpr double min_linear_speed_for_steering_mps = 1e-6;
constexpr double min_steering_angle_rad = 1e-9;
constexpr double max_allowed_steering_rad = (0.5 * std::numbers::pi) - 1e-3;

bool is_positive_finite(double value) noexcept {
  return std::isfinite(value) && value > 0.0;
}

void validate_params(const AckermannParams& params) {
  if (!is_positive_finite(params.wheelbase_m)) {
    throw std::invalid_argument("wheelbase_m deve ser finito e positivo");
  }
  if (!is_positive_finite(params.track_width_m)) {
    throw std::invalid_argument("track_width_m deve ser finito e positivo");
  }
  if (!is_positive_finite(params.max_steering_angle_rad) ||
      params.max_steering_angle_rad >= max_allowed_steering_rad) {
    throw std::invalid_argument("max_steering_angle_rad deve estar em (0, pi/2)");
  }
  if (!is_positive_finite(params.max_linear_speed_mps)) {
    throw std::invalid_argument("max_linear_speed_mps deve ser finito e positivo");
  }
  if (!is_positive_finite(params.max_steering_rate_rad_per_s)) {
    throw std::invalid_argument("max_steering_rate_rad_per_s deve ser finito e positivo");
  }

  // O centro instantaneo de rotacao (ICR) precisa ficar fora da bitola do eixo traseiro.
  const double min_radius = params.wheelbase_m / std::tan(params.max_steering_angle_rad);
  if (min_radius <= 0.5 * params.track_width_m) {
    throw std::invalid_argument("raio minimo de giro deve superar metade da bitola");
  }
}

void validate_dt(double dt_s) {
  if (!std::isfinite(dt_s) || dt_s < 0.0) {
    throw std::invalid_argument("dt_s deve ser finito e nao negativo");
  }
}

} // namespace

AckermannModel::AckermannModel(const AckermannParams& params) : params_(params) {
  validate_params(params_);
}

double AckermannModel::min_turning_radius_m() const noexcept {
  return params_.wheelbase_m / std::tan(params_.max_steering_angle_rad);
}

double AckermannModel::max_curvature_inv_m() const noexcept {
  return std::tan(params_.max_steering_angle_rad) / params_.wheelbase_m;
}

AckermannCommand AckermannModel::clamp_command(AckermannCommand command) const noexcept {
  const double speed = std::isfinite(command.linear_velocity_mps)
                           ? std::clamp(command.linear_velocity_mps, -params_.max_linear_speed_mps,
                                        params_.max_linear_speed_mps)
                           : 0.0;
  const double steering =
      std::isfinite(command.steering_angle_rad)
          ? std::clamp(command.steering_angle_rad, -params_.max_steering_angle_rad,
                       params_.max_steering_angle_rad)
          : 0.0;
  return AckermannCommand{.linear_velocity_mps = speed, .steering_angle_rad = steering};
}

AckermannCommand AckermannModel::apply_rate_limit(AckermannCommand previous,
                                                  AckermannCommand target, double dt_s) const {
  validate_dt(dt_s);
  const AckermannCommand clamped_prev = clamp_command(previous);
  const AckermannCommand clamped_target = clamp_command(target);

  const double max_delta = params_.max_steering_rate_rad_per_s * dt_s;
  const double diff = clamped_target.steering_angle_rad - clamped_prev.steering_angle_rad;
  const double limited_steering =
      clamped_prev.steering_angle_rad + std::clamp(diff, -max_delta, max_delta);

  return AckermannCommand{
      .linear_velocity_mps = clamped_target.linear_velocity_mps,
      .steering_angle_rad = limited_steering,
  };
}

AckermannCommand AckermannModel::command_from_twist(Twist2D twist) const noexcept {
  if (!std::isfinite(twist.linear_x_mps) || !std::isfinite(twist.angular_z_rad_per_s)) {
    return AckermannCommand{};
  }
  const double clamped_v =
      std::clamp(twist.linear_x_mps, -params_.max_linear_speed_mps, params_.max_linear_speed_mps);
  if (std::abs(clamped_v) < min_linear_speed_for_steering_mps) {
    return AckermannCommand{.linear_velocity_mps = 0.0, .steering_angle_rad = 0.0};
  }

  const double desired_steering =
      std::atan((twist.angular_z_rad_per_s * params_.wheelbase_m) / clamped_v);
  return clamp_command(AckermannCommand{
      .linear_velocity_mps = clamped_v,
      .steering_angle_rad = desired_steering,
  });
}

Twist2D AckermannModel::twist_from_command(AckermannCommand command) const noexcept {
  const AckermannCommand clamped = clamp_command(command);
  const double omega =
      (clamped.linear_velocity_mps / params_.wheelbase_m) * std::tan(clamped.steering_angle_rad);
  return Twist2D{
      .linear_x_mps = clamped.linear_velocity_mps,
      .angular_z_rad_per_s = omega,
  };
}

WheelSteeringAngles AckermannModel::wheel_angles(double equivalent_steering_rad) const noexcept {
  const double clamped = std::isfinite(equivalent_steering_rad)
                             ? std::clamp(equivalent_steering_rad, -params_.max_steering_angle_rad,
                                          params_.max_steering_angle_rad)
                             : 0.0;
  if (std::abs(clamped) < min_steering_angle_rad) {
    return WheelSteeringAngles{.left_rad = 0.0, .right_rad = 0.0};
  }

  const double turn_radius = params_.wheelbase_m / std::tan(clamped);
  const double half_track = 0.5 * params_.track_width_m;
  return WheelSteeringAngles{
      .left_rad = std::atan(params_.wheelbase_m / (turn_radius - half_track)),
      .right_rad = std::atan(params_.wheelbase_m / (turn_radius + half_track)),
  };
}

Pose2D AckermannModel::integrate_pose_midpoint(const Pose2D& pose, AckermannCommand command,
                                               double dt_s) const {
  validate_dt(dt_s);
  const Twist2D twist = twist_from_command(command);
  const double mid_yaw = pose.yaw_rad + (0.5 * twist.angular_z_rad_per_s * dt_s);
  return Pose2D{
      .x_m = pose.x_m + (twist.linear_x_mps * std::cos(mid_yaw) * dt_s),
      .y_m = pose.y_m + (twist.linear_x_mps * std::sin(mid_yaw) * dt_s),
      .yaw_rad = normalize_angle(pose.yaw_rad + (twist.angular_z_rad_per_s * dt_s)),
  };
}

} // namespace dauernav_core
