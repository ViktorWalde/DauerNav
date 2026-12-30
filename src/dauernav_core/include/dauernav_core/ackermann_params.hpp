#pragma once

namespace dauernav_core {

struct AckermannParams {
  double wheelbase_m{2.0};
  double track_width_m{1.2};
  double max_steering_angle_rad{0.6};
  double max_linear_speed_mps{5.0};
  double max_steering_rate_rad_per_s{1.0};
};

struct AckermannCommand {
  double linear_velocity_mps{0.0};
  double steering_angle_rad{0.0};
};

struct WheelSteeringAngles {
  double left_rad{0.0};
  double right_rad{0.0};
};

// Validates physical vehicle parameters; throws std::invalid_argument on violation.
void validate_ackermann_params(const AckermannParams& params);

// Clamps linear speed and steering angle to physical limits; non-finite values map to zero.
[[nodiscard]] AckermannCommand clamp_ackermann_command(const AckermannParams& params,
                                                       AckermannCommand command) noexcept;

} // namespace dauernav_core
