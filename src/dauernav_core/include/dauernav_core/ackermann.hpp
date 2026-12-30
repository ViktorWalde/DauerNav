#pragma once

#include "dauernav_core/geometry.hpp"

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

// Modelo cinematico de bicicleta Ackermann com origem no centro do eixo traseiro (REP-103).
class AckermannModel {
public:
  explicit AckermannModel(const AckermannParams& params);

  [[nodiscard]] const AckermannParams& params() const noexcept { return params_; }

  // Raio minimo de giro no centro do eixo traseiro: R_min = L / tan(delta_max).
  [[nodiscard]] double min_turning_radius_m() const noexcept;

  // Curvatura maxima executavel: kappa_max = tan(delta_max) / L.
  [[nodiscard]] double max_curvature_inv_m() const noexcept;

  // Satura velocidade e angulo de estercamento dentro dos limites fisicos.
  [[nodiscard]] AckermannCommand clamp_command(AckermannCommand command) const noexcept;

  // Aplica limite de taxa de estercamento entre o comando anterior e o alvo.
  [[nodiscard]] AckermannCommand apply_rate_limit(AckermannCommand previous,
                                                  AckermannCommand target, double dt_s) const;

  // Converte velocidade longitudinal e taxa angular (v, omega) em comando Ackermann (v, delta).
  [[nodiscard]] AckermannCommand command_from_twist(Twist2D twist) const noexcept;

  // Calcula velocidade linear e taxa angular resultantes de um comando Ackermann.
  [[nodiscard]] Twist2D twist_from_command(AckermannCommand command) const noexcept;

  // Calcula angulos individuais das rodas dianteiras (esquerda/direita) pela geometria Ackermann.
  [[nodiscard]] WheelSteeringAngles wheel_angles(double equivalent_steering_rad) const noexcept;

  // Integra pose em SE(2) usando metodo do ponto medio (Runge-Kutta de 2a ordem).
  [[nodiscard]] Pose2D integrate_pose_midpoint(const Pose2D& pose, AckermannCommand command,
                                               double dt_s) const;

private:
  AckermannParams params_;
};

} // namespace dauernav_core
