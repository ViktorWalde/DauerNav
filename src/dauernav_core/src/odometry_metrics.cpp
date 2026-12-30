#include "dauernav_core/odometry_metrics.hpp"

#include "dauernav_core/validation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dauernav_core {

namespace {

void require_finite_pose(const Pose2D& pose) {
  require_finite(pose.x_m, "pose.x_m");
  require_finite(pose.y_m, "pose.y_m");
  require_finite(pose.yaw_rad, "pose.yaw_rad");
}

} // namespace

PoseErrorSample compute_pose_error(const Pose2D& reference, const Pose2D& estimated) noexcept {
  const double dx = estimated.x_m - reference.x_m;
  const double dy = estimated.y_m - reference.y_m;
  const double dyaw = normalize_angle(estimated.yaw_rad - reference.yaw_rad);
  return PoseErrorSample{
      .position_error_m = std::hypot(dx, dy),
      .abs_yaw_error_rad = std::abs(dyaw),
  };
}

void OdometryErrorAccumulator::add_sample(const Pose2D& reference, const Pose2D& estimated) {
  require_finite_pose(reference);
  require_finite_pose(estimated);

  if (previous_reference_.has_value()) {
    const double step_dx = reference.x_m - previous_reference_->x_m;
    const double step_dy = reference.y_m - previous_reference_->y_m;
    reference_path_length_m_ += std::hypot(step_dx, step_dy);
  }
  previous_reference_ = reference;

  const PoseErrorSample sample = compute_pose_error(reference, estimated);
  ++sample_count_;
  sum_sq_position_error_m2_ += sample.position_error_m * sample.position_error_m;
  sum_sq_yaw_error_rad2_ += sample.abs_yaw_error_rad * sample.abs_yaw_error_rad;
  max_position_error_m_ = std::max(max_position_error_m_, sample.position_error_m);
  max_yaw_error_rad_ = std::max(max_yaw_error_rad_, sample.abs_yaw_error_rad);
  final_position_error_m_ = sample.position_error_m;
  final_yaw_error_rad_ = sample.abs_yaw_error_rad;
}

void OdometryErrorAccumulator::reset() noexcept {
  sample_count_ = 0;
  sum_sq_position_error_m2_ = 0.0;
  sum_sq_yaw_error_rad2_ = 0.0;
  max_position_error_m_ = 0.0;
  max_yaw_error_rad_ = 0.0;
  final_position_error_m_ = 0.0;
  final_yaw_error_rad_ = 0.0;
  reference_path_length_m_ = 0.0;
  previous_reference_.reset();
}

OdometryErrorMetrics OdometryErrorAccumulator::finalize() const noexcept {
  if (sample_count_ == 0) {
    return OdometryErrorMetrics{};
  }
  const auto count = static_cast<double>(sample_count_);
  const double drift_ratio =
      reference_path_length_m_ > 0.0 ? final_position_error_m_ / reference_path_length_m_ : 0.0;
  return OdometryErrorMetrics{
      .sample_count = sample_count_,
      .position_rmse_m = std::sqrt(sum_sq_position_error_m2_ / count),
      .max_position_error_m = max_position_error_m_,
      .final_position_error_m = final_position_error_m_,
      .yaw_rmse_rad = std::sqrt(sum_sq_yaw_error_rad2_ / count),
      .max_yaw_error_rad = max_yaw_error_rad_,
      .final_yaw_error_rad = final_yaw_error_rad_,
      .reference_path_length_m = reference_path_length_m_,
      .drift_ratio = drift_ratio,
  };
}

OdometryErrorMetrics evaluate_odometry_error(std::span<const Pose2D> reference,
                                             std::span<const Pose2D> estimated) {
  if (reference.empty()) {
    throw std::invalid_argument("trajectory sequences must not be empty");
  }
  if (reference.size() != estimated.size()) {
    throw std::invalid_argument("reference and estimated trajectories must have equal length");
  }

  OdometryErrorAccumulator accumulator;
  for (std::size_t idx = 0; idx < reference.size(); ++idx) {
    accumulator.add_sample(reference[idx], estimated[idx]);
  }
  return accumulator.finalize();
}

} // namespace dauernav_core
