#pragma once

#include "dauernav_core/ackermann_params.hpp"

namespace dauernav_core {

// Enforces steering angle rate limits between consecutive Ackermann commands.
class SteeringRateLimiter {
public:
  explicit SteeringRateLimiter(const AckermannParams& params);

  // Clamps both inputs to physical bounds and caps steering change by max_steering_rate * dt_s.
  [[nodiscard]] AckermannCommand apply(AckermannCommand previous, AckermannCommand target,
                                       double dt_s) const;

private:
  AckermannParams params_;
};

} // namespace dauernav_core
