#include "dauernav_core/odometry_metrics.hpp"

#include <array>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace {

using dauernav_core::compute_pose_error;
using dauernav_core::evaluate_odometry_error;
using dauernav_core::OdometryErrorAccumulator;
using dauernav_core::OdometryErrorMetrics;
using dauernav_core::Pose2D;
using dauernav_core::PoseErrorSample;

constexpr double tolerance = 1e-9;

TEST(OdometryMetricsTest, ComputesWrappedYawAndEuclideanPositionError) {
  const Pose2D reference{.x_m = 1.0, .y_m = 2.0, .yaw_rad = std::numbers::pi - 0.05};
  const Pose2D estimated{.x_m = 4.0, .y_m = 6.0, .yaw_rad = -std::numbers::pi + 0.05};

  const PoseErrorSample sample = compute_pose_error(reference, estimated);
  EXPECT_NEAR(sample.position_error_m, 5.0, tolerance);
  EXPECT_NEAR(sample.abs_yaw_error_rad, 0.10, tolerance);
}

TEST(OdometryMetricsTest, EvaluatesZeroErrorForIdenticalTrajectories) {
  const std::array<Pose2D, 3> path{{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 3.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 3.0, .y_m = 4.0, .yaw_rad = 0.5 * std::numbers::pi},
  }};

  const OdometryErrorMetrics metrics = evaluate_odometry_error(path, path);
  EXPECT_EQ(metrics.sample_count, 3U);
  EXPECT_NEAR(metrics.position_rmse_m, 0.0, tolerance);
  EXPECT_NEAR(metrics.max_position_error_m, 0.0, tolerance);
  EXPECT_NEAR(metrics.final_position_error_m, 0.0, tolerance);
  EXPECT_NEAR(metrics.yaw_rmse_rad, 0.0, tolerance);
  EXPECT_NEAR(metrics.reference_path_length_m, 7.0, tolerance);
  EXPECT_NEAR(metrics.drift_ratio, 0.0, tolerance);
}

TEST(OdometryMetricsTest, ComputesRmseMaxFinalAndDriftRatio) {
  const std::vector<Pose2D> reference{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 5.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 10.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  const std::vector<Pose2D> estimated{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 5.0, .y_m = 0.3, .yaw_rad = 0.03},
      {.x_m = 10.0, .y_m = 0.4, .yaw_rad = -0.04},
  };

  const OdometryErrorMetrics metrics = evaluate_odometry_error(reference, estimated);
  EXPECT_EQ(metrics.sample_count, 3U);
  EXPECT_NEAR(metrics.position_rmse_m, std::sqrt((0.0 + 0.09 + 0.16) / 3.0), tolerance);
  EXPECT_NEAR(metrics.max_position_error_m, 0.4, tolerance);
  EXPECT_NEAR(metrics.final_position_error_m, 0.4, tolerance);
  EXPECT_NEAR(metrics.yaw_rmse_rad, std::sqrt((0.0 + 0.0009 + 0.0016) / 3.0), tolerance);
  EXPECT_NEAR(metrics.max_yaw_error_rad, 0.04, tolerance);
  EXPECT_NEAR(metrics.final_yaw_error_rad, 0.04, tolerance);
  EXPECT_NEAR(metrics.reference_path_length_m, 10.0, tolerance);
  EXPECT_NEAR(metrics.drift_ratio, 0.04, tolerance);
}

TEST(OdometryMetricsTest, RejectsInvalidInputsAndSupportsReset) {
  OdometryErrorAccumulator acc;
  EXPECT_EQ(acc.finalize().sample_count, 0U);

  const Pose2D valid{.x_m = 1.0, .y_m = 2.0, .yaw_rad = 0.1};
  const Pose2D invalid{.x_m = std::numeric_limits<double>::quiet_NaN(), .y_m = 0.0, .yaw_rad = 0.0};
  EXPECT_THROW(acc.add_sample(invalid, valid), std::invalid_argument);
  EXPECT_THROW(acc.add_sample(valid, invalid), std::invalid_argument);

  acc.add_sample(valid, Pose2D{.x_m = 2.0, .y_m = 2.0, .yaw_rad = 0.1});
  EXPECT_EQ(acc.finalize().sample_count, 1U);
  acc.reset();
  EXPECT_EQ(acc.finalize().sample_count, 0U);

  const std::vector<Pose2D> empty;
  const std::vector<Pose2D> single{valid};
  EXPECT_THROW((void)evaluate_odometry_error(empty, empty), std::invalid_argument);
  EXPECT_THROW((void)evaluate_odometry_error(single, empty), std::invalid_argument);
}

} // namespace
