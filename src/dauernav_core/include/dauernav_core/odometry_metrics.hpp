#pragma once

#include "dauernav_core/geometry.hpp"

#include <cstddef>
#include <optional>
#include <span>

namespace dauernav_core {

struct PoseErrorSample {
  double position_error_m{0.0};
  double abs_yaw_error_rad{0.0};
};

struct OdometryErrorMetrics {
  std::size_t sample_count{0};
  double position_rmse_m{0.0};
  double max_position_error_m{0.0};
  double final_position_error_m{0.0};
  double yaw_rmse_rad{0.0};
  double max_yaw_error_rad{0.0};
  double final_yaw_error_rad{0.0};
  double reference_path_length_m{0.0};
  double drift_ratio{0.0};
};

// Computes instantaneous SE(2) position and wrapped absolute heading error.
[[nodiscard]] PoseErrorSample compute_pose_error(const Pose2D& reference,
                                                 const Pose2D& estimated) noexcept;

// Streaming accumulator for trajectory error evaluation against ground truth.
class OdometryErrorAccumulator {
public:
  // Adds one time-aligned (reference, estimated) pose pair; throws on non-finite coordinates.
  void add_sample(const Pose2D& reference, const Pose2D& estimated);

  void reset() noexcept;

  [[nodiscard]] OdometryErrorMetrics finalize() const noexcept;

private:
  std::size_t sample_count_{0};
  double sum_sq_position_error_m2_{0.0};
  double sum_sq_yaw_error_rad2_{0.0};
  double max_position_error_m_{0.0};
  double max_yaw_error_rad_{0.0};
  double final_position_error_m_{0.0};
  double final_yaw_error_rad_{0.0};
  double reference_path_length_m_{0.0};
  std::optional<Pose2D> previous_reference_;
};

// Evaluates SE(2) odometry error over equal-length non-empty pose sequences.
[[nodiscard]] OdometryErrorMetrics evaluate_odometry_error(std::span<const Pose2D> reference,
                                                           std::span<const Pose2D> estimated);

} // namespace dauernav_core
