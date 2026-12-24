/**
 * @file as5048a.hpp
 * @brief SPI words of the AS5048A magnetic encoder, without any I/O.
 *
 * From the datasheet DS000298 version 4-00. A reply arrives one word after its command.
 */
#pragma once

#include <bit>
#include <cstdint>
#include <optional>

namespace pendulum::hw::as5048a {

inline constexpr int kCountsPerTurn = 16384;           ///< 14 bits.
inline constexpr std::uint16_t kNop = 0x0000;          ///< Empty register.
inline constexpr std::uint16_t kClearError = 0x0001;   ///< Reading it clears the error flag.
inline constexpr std::uint16_t kDiagnostics = 0x3FFD;  ///< Magnet diagnostics and gain.
inline constexpr std::uint16_t kAngle = 0x3FFF;        ///< Angle.

/// Command word that reads a register, with even parity in bit 15 and "read" in bit 14.
constexpr std::uint16_t readCommand(std::uint16_t address) {
    const auto word = static_cast<std::uint16_t>(0x4000U | (address & 0x3FFFU));
    return static_cast<std::uint16_t>(word | (std::popcount(word) % 2 != 0 ? 0x8000U : 0U));
}

/// The 14 data bits of a reply; empty if the parity is wrong or the error flag is set.
constexpr std::optional<std::uint16_t> decodeReply(std::uint16_t word) {
    if (std::popcount(word) % 2 != 0 || (word & 0x4000U) != 0) {
        return std::nullopt;
    }
    return static_cast<std::uint16_t>(word & 0x3FFFU);
}

/// True if the diagnostics register reports a magnet of the right strength.
constexpr bool magnetGood(std::uint16_t diagnostics) {
    constexpr unsigned kCompensationFinished = 1U << 8U;
    constexpr unsigned kOverflowOrFieldAlarm = 1U << 9U | 1U << 10U | 1U << 11U;
    return (diagnostics & kCompensationFinished) != 0 && (diagnostics & kOverflowOrFieldAlarm) == 0;
}

}  // namespace pendulum::hw::as5048a
