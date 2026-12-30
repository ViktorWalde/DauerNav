#include "dauernav_core/geometry.hpp"
#include "dauernav_core/validation.hpp"

#include <gtest/gtest.h>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace {

using dauernav_core::is_positive_finite;
using dauernav_core::normalize_angle;
using dauernav_core::require_finite;
using dauernav_core::require_non_negative_finite;
using dauernav_core::require_positive_finite;

constexpr double tolerance = 1e-9;

TEST(GeometryTest, NormalizesAnglesIntoHalfOpenRange) {
  EXPECT_NEAR(normalize_angle(0.0), 0.0, tolerance);
  EXPECT_NEAR(normalize_angle(std::numbers::pi), std::numbers::pi, tolerance);
  EXPECT_NEAR(normalize_angle(-std::numbers::pi), std::numbers::pi, tolerance);
  EXPECT_NEAR(normalize_angle(3.0 * std::numbers::pi), std::numbers::pi, tolerance);
  EXPECT_NEAR(normalize_angle(-2.5 * std::numbers::pi), -0.5 * std::numbers::pi, tolerance);
  EXPECT_NEAR(normalize_angle(std::numeric_limits<double>::quiet_NaN()), 0.0, tolerance);
}

TEST(ValidationTest, EnforcesFiniteDomainConstraints) {
  EXPECT_TRUE(is_positive_finite(1.0));
  EXPECT_FALSE(is_positive_finite(0.0));
  EXPECT_FALSE(is_positive_finite(-1.0));
  EXPECT_FALSE(is_positive_finite(std::numeric_limits<double>::infinity()));

  EXPECT_NO_THROW(require_finite(-12.5, "coord"));
  EXPECT_THROW(require_finite(std::numeric_limits<double>::quiet_NaN(), "coord"),
               std::invalid_argument);
  EXPECT_THROW(require_finite(std::numeric_limits<double>::infinity(), "coord"),
               std::invalid_argument);

  EXPECT_NO_THROW(require_positive_finite(0.5, "param"));
  EXPECT_THROW(require_positive_finite(0.0, "param"), std::invalid_argument);
  EXPECT_THROW(require_positive_finite(std::numeric_limits<double>::quiet_NaN(), "param"),
               std::invalid_argument);

  EXPECT_NO_THROW(require_non_negative_finite(0.0, "dt_s"));
  EXPECT_THROW(require_non_negative_finite(-0.01, "dt_s"), std::invalid_argument);
}

} // namespace
