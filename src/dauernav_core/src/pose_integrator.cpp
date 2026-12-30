#include "dauernav_core/pose_integrator.hpp"

#include "dauernav_core/validation.hpp"

#include <cmath>

namespace dauernav_core {

Pose2D EulerPoseIntegrator::integrate(const Pose2D& pose, Twist2D twist, double dt_s) const {
  require_non_negative_finite(dt_s, "dt_s");
  return Pose2D{
      .x_m = pose.x_m + (twist.linear_x_mps * std::cos(pose.yaw_rad) * dt_s),
      .y_m = pose.y_m + (twist.linear_x_mps * std::sin(pose.yaw_rad) * dt_s),
      .yaw_rad = normalize_angle(pose.yaw_rad + (twist.angular_z_rad_per_s * dt_s)),
  };
}

Pose2D MidpointPoseIntegrator::integrate(const Pose2D& pose, Twist2D twist, double dt_s) const {
  require_non_negative_finite(dt_s, "dt_s");
  const double mid_yaw = pose.yaw_rad + (0.5 * twist.angular_z_rad_per_s * dt_s);
  return Pose2D{
      .x_m = pose.x_m + (twist.linear_x_mps * std::cos(mid_yaw) * dt_s),
      .y_m = pose.y_m + (twist.linear_x_mps * std::sin(mid_yaw) * dt_s),
      .yaw_rad = normalize_angle(pose.yaw_rad + (twist.angular_z_rad_per_s * dt_s)),
  };
}

} // namespace dauernav_core
