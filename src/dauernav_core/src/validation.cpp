#include "dauernav_core/validation.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace dauernav_core {

bool is_positive_finite(double value) noexcept {
  return std::isfinite(value) && value > 0.0;
}

void require_finite(double value, std::string_view name) {
  if (!std::isfinite(value)) {
    throw std::invalid_argument(std::string(name) + " must be finite");
  }
}

void require_positive_finite(double value, std::string_view name) {
  if (!is_positive_finite(value)) {
    throw std::invalid_argument(std::string(name) + " must be finite and positive");
  }
}

void require_non_negative_finite(double value, std::string_view name) {
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and non-negative");
  }
}

} // namespace dauernav_core
