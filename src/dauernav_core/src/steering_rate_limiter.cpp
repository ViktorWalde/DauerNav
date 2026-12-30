#include "dauernav_core/steering_rate_limiter.hpp"

#include "dauernav_core/validation.hpp"

#include <algorithm>

namespace dauernav_core {

SteeringRateLimiter::SteeringRateLimiter(const AckermannParams& params) : params_(params) {
  validate_ackermann_params(params_);
}

AckermannCommand SteeringRateLimiter::apply(AckermannCommand previous, AckermannCommand target,
                                            double dt_s) const {
  require_non_negative_finite(dt_s, "dt_s");
  const AckermannCommand clamped_prev = clamp_ackermann_command(params_, previous);
  const AckermannCommand clamped_target = clamp_ackermann_command(params_, target);

  const double max_delta = params_.max_steering_rate_rad_per_s * dt_s;
  const double diff = clamped_target.steering_angle_rad - clamped_prev.steering_angle_rad;
  const double limited_steering =
      clamped_prev.steering_angle_rad + std::clamp(diff, -max_delta, max_delta);

  return AckermannCommand{
      .linear_velocity_mps = clamped_target.linear_velocity_mps,
      .steering_angle_rad = limited_steering,
  };
}

} // namespace dauernav_core
