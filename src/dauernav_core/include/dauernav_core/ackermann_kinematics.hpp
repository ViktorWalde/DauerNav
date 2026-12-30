#pragma once

#include "dauernav_core/ackermann_params.hpp"
#include "dauernav_core/geometry.hpp"

namespace dauernav_core {

// Ackermann bicycle kinematic model with origin at the rear-axle center (REP-103).
class AckermannKinematics {
public:
  explicit AckermannKinematics(const AckermannParams& params);

  [[nodiscard]] const AckermannParams& params() const noexcept { return params_; }

  // Minimum turning radius at the rear-axle center: R_min = L / tan(delta_max).
  [[nodiscard]] double min_turning_radius_m() const noexcept;

  // Maximum achievable curvature: kappa_max = tan(delta_max) / L.
  [[nodiscard]] double max_curvature_inv_m() const noexcept;

  // Converts longitudinal speed and yaw rate (v, omega) into a clamped Ackermann command.
  [[nodiscard]] AckermannCommand command_from_twist(Twist2D twist) const noexcept;

  // Computes resulting longitudinal speed and yaw rate from an Ackermann command.
  [[nodiscard]] Twist2D twist_from_command(AckermannCommand command) const noexcept;

  // Computes left/right front wheel angles using exact Ackermann steering geometry.
  [[nodiscard]] WheelSteeringAngles wheel_angles(double equivalent_steering_rad) const noexcept;

private:
  AckermannParams params_;
};

} // namespace dauernav_core
