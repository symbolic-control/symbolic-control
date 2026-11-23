/** @file stencil.hpp
 *  @brief Execution choices and threshold certificate for the thermal ring.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

#include "../../models/thermal/ring.hpp"

namespace symbolic::thermal {

using CellDigit = std::uint8_t;
using HeaterDigit = std::uint8_t;
inline constexpr int neighbour_sums = 2 * cells_per_room - 1;
using LocalHeaterMasks = std::array<std::array<std::uint8_t, cells_per_room>, neighbour_sums>;

enum class StencilKernel { table, threshold, simd };
struct StencilExecution {
    StencilKernel kernel = StencilKernel::table;
    std::size_t workers = 1;
};

// An input window has one halo digit on each side. One such window plus its
// separately writable output uses 64 KiB + 2 bytes for the streaming CLI.
inline constexpr std::size_t stencil_block_rooms = 32 * 1024;

struct HeaterThreshold {
    CellDigit sum_cutoff;
    CellDigit own_cutoff;

    /** @brief Fits a rule and checks the least allowed heater in every mask. */
    [[nodiscard]] static std::optional<HeaterThreshold> certify(const LocalHeaterMasks& masks) noexcept;

    /** @pre sum is the sum of two valid cell digits and own is a valid digit. */
    [[nodiscard]] constexpr HeaterDigit select(CellDigit sum, CellDigit own) const noexcept {
        static_assert(neighbour_sums <= std::numeric_limits<CellDigit>::max());
        const auto score = static_cast<CellDigit>(sum + (own >= own_cutoff));
        return static_cast<HeaterDigit>(score < sum_cutoff);
    }
};

namespace detail {
// Both spans are disjoint. window contains output.size() + 2 valid digits.
void threshold_simd(HeaterThreshold rule, std::span<const CellDigit> window,
                    std::span<HeaterDigit> output) noexcept;
}

} // namespace symbolic::thermal
