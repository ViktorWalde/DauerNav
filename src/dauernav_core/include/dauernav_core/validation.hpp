#pragma once

#include <string_view>

namespace dauernav_core {

// Returns true if value is finite and strictly positive.
[[nodiscard]] bool is_positive_finite(double value) noexcept;

// Throws std::invalid_argument if value is not finite.
void require_finite(double value, std::string_view name);

// Throws std::invalid_argument if value is not finite and strictly positive.
void require_positive_finite(double value, std::string_view name);

// Throws std::invalid_argument if value is not finite or is negative.
void require_non_negative_finite(double value, std::string_view name);

} // namespace dauernav_core
