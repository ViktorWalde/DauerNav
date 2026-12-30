#pragma once

#include "dauernav_core/geometry.hpp"

namespace dauernav_core {

// Open/Closed extension point for deterministic SE(2) odometry integrators.
class PoseIntegrator {
public:
  PoseIntegrator() = default;
  virtual ~PoseIntegrator() = default;
  PoseIntegrator(const PoseIntegrator&) = delete;
  PoseIntegrator& operator=(const PoseIntegrator&) = delete;
  PoseIntegrator(PoseIntegrator&&) = delete;
  PoseIntegrator& operator=(PoseIntegrator&&) = delete;

  // Integrates a 2D pose forward by dt_s seconds under a body-frame twist.
  [[nodiscard]] virtual Pose2D integrate(const Pose2D& pose, Twist2D twist, double dt_s) const = 0;
};

// First-order explicit Euler integrator in SE(2).
class EulerPoseIntegrator final : public PoseIntegrator {
public:
  [[nodiscard]] Pose2D integrate(const Pose2D& pose, Twist2D twist, double dt_s) const override;
};

// Second-order Runge-Kutta (midpoint) integrator in SE(2).
class MidpointPoseIntegrator final : public PoseIntegrator {
public:
  [[nodiscard]] Pose2D integrate(const Pose2D& pose, Twist2D twist, double dt_s) const override;
};

} // namespace dauernav_core
