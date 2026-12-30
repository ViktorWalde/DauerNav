#include "dauernav_core/ackermann_kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace dauernav_core {

namespace {

constexpr double min_linear_speed_for_steering_mps = 1e-6;
constexpr double min_steering_angle_rad = 1e-9;

} // namespace

AckermannKinematics::AckermannKinematics(const AckermannParams& params) : params_(params) {
  validate_ackermann_params(params_);
}

double AckermannKinematics::min_turning_radius_m() const noexcept {
  return params_.wheelbase_m / std::tan(params_.max_steering_angle_rad);
}

double AckermannKinematics::max_curvature_inv_m() const noexcept {
  return std::tan(params_.max_steering_angle_rad) / params_.wheelbase_m;
}

AckermannCommand AckermannKinematics::command_from_twist(Twist2D twist) const noexcept {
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
  return clamp_ackermann_command(params_, AckermannCommand{
                                              .linear_velocity_mps = clamped_v,
                                              .steering_angle_rad = desired_steering,
                                          });
}

Twist2D AckermannKinematics::twist_from_command(AckermannCommand command) const noexcept {
  const AckermannCommand clamped = clamp_ackermann_command(params_, command);
  const double omega =
      (clamped.linear_velocity_mps / params_.wheelbase_m) * std::tan(clamped.steering_angle_rad);
  return Twist2D{
      .linear_x_mps = clamped.linear_velocity_mps,
      .angular_z_rad_per_s = omega,
  };
}

WheelSteeringAngles
AckermannKinematics::wheel_angles(double equivalent_steering_rad) const noexcept {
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

} // namespace dauernav_core
