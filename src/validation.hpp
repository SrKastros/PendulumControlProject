/**
 * @file validation.hpp
 * @brief Checks shared by the parameter structures; internal to the library.
 */
#pragma once

#include <cmath>
#include <stdexcept>
#include <string>

namespace pendulum::detail {

/// @throws std::invalid_argument unless the value is finite and above zero.
inline void requirePositive(double value, const char* name) {
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(std::string(name) + " must be positive");
    }
}

/// @throws std::invalid_argument unless the value is finite and at least zero.
inline void requireNonNegative(double value, const char* name) {
    if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument(std::string(name) + " must not be negative");
    }
}

}  // namespace pendulum::detail
