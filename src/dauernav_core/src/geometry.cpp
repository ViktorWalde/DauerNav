#include "dauernav_core/geometry.hpp"

#include <cmath>
#include <numbers>

namespace dauernav_core {

double normalize_angle(double radians) noexcept {
  if (!std::isfinite(radians)) {
    return 0.0;
  }
  constexpr double two_pi = 2.0 * std::numbers::pi;
  double wrapped = std::fmod(radians + std::numbers::pi, two_pi);
  if (wrapped <= 0.0) {
    wrapped += two_pi;
  }
  return wrapped - std::numbers::pi;
}

} // namespace dauernav_core
