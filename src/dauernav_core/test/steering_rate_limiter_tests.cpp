#include "dauernav_core/ackermann_params.hpp"
#include "dauernav_core/steering_rate_limiter.hpp"

#include <gtest/gtest.h>
#include <stdexcept>

namespace {

using dauernav_core::AckermannCommand;
using dauernav_core::AckermannParams;
using dauernav_core::SteeringRateLimiter;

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

TEST(SteeringRateLimiterTest, CapsSteeringDeltaPerStep) {
  const SteeringRateLimiter limiter(default_tractor_params());
  const AckermannCommand prev{.linear_velocity_mps = 2.0, .steering_angle_rad = 0.0};
  const AckermannCommand target{.linear_velocity_mps = 2.0, .steering_angle_rad = 0.5};

  const AckermannCommand limited = limiter.apply(prev, target, 0.1);
  EXPECT_NEAR(limited.linear_velocity_mps, 2.0, tolerance);
  EXPECT_NEAR(limited.steering_angle_rad, 0.08, tolerance);
  EXPECT_THROW((void)limiter.apply(prev, target, -0.1), std::invalid_argument);
}

} // namespace
