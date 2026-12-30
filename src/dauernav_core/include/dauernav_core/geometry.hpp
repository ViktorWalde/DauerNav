#pragma once

namespace dauernav_core {

struct Pose2D {
  double x_m{0.0};
  double y_m{0.0};
  double yaw_rad{0.0};
};

struct Twist2D {
  double linear_x_mps{0.0};
  double angular_z_rad_per_s{0.0};
};

// Normaliza um angulo em radianos para o intervalo (-pi, pi].
[[nodiscard]] double normalize_angle(double radians) noexcept;

} // namespace dauernav_core
