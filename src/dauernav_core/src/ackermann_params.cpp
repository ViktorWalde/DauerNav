#include "dauernav_core/ackermann_params.hpp"

#include "dauernav_core/validation.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace dauernav_core {

namespace {

constexpr double max_allowed_steering_rad = (0.5 * std::numbers::pi) - 1e-3;

} // namespace

void validate_ackermann_params(const AckermannParams& params) {
  require_positive_finite(params.wheelbase_m, "wheelbase_m");
  require_positive_finite(params.track_width_m, "track_width_m");
  require_positive_finite(params.max_steering_angle_rad, "max_steering_angle_rad");
  if (params.max_steering_angle_rad >= max_allowed_steering_rad) {
    throw std::invalid_argument("max_steering_angle_rad must be in (0, pi/2)");
  }
  require_positive_finite(params.max_linear_speed_mps, "max_linear_speed_mps");
  require_positive_finite(params.max_steering_rate_rad_per_s, "max_steering_rate_rad_per_s");

  // The instantaneous center of rotation (ICR) must lie outside the rear axle track width.
  const double min_radius = params.wheelbase_m / std::tan(params.max_steering_angle_rad);
  if (min_radius <= 0.5 * params.track_width_m) {
    throw std::invalid_argument("minimum turning radius must exceed half the track width");
  }
}

AckermannCommand clamp_ackermann_command(const AckermannParams& params,
                                         AckermannCommand command) noexcept {
  const double speed = std::isfinite(command.linear_velocity_mps)
                           ? std::clamp(command.linear_velocity_mps, -params.max_linear_speed_mps,
                                        params.max_linear_speed_mps)
                           : 0.0;
  const double steering =
      std::isfinite(command.steering_angle_rad)
          ? std::clamp(command.steering_angle_rad, -params.max_steering_angle_rad,
                       params.max_steering_angle_rad)
          : 0.0;
  return AckermannCommand{.linear_velocity_mps = speed, .steering_angle_rad = steering};
}

} // namespace dauernav_core
