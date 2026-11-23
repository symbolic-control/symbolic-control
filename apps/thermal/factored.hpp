/**
 * @file factored.hpp
 * @brief Local box abstraction and safety synthesis for the fixed thermal ring.
 */

#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>

#include "stencil.hpp"

namespace symbolic::thermal {

/** @brief Returns the half-open cell owner, including 22 in the final cell.
 *  @pre The temperature is finite and inside the closed comfort interval.
 */
[[nodiscard]]
inline CellDigit temperature_cell(Real temperature) noexcept {
    // On [17, 22] the subtraction is exact (Sterbenz's lemma), as is scaling by two.
    const auto digit = static_cast<int>((temperature - minimum_temperature) * cell_units_per_degree);
    return static_cast<CellDigit>(std::min(digit, cells_per_room - 1));
}

struct LocalSuccessors {
    CellDigit first;      ///< First ordinary successor digit.
    CellDigit past_last;  ///< One past the last ordinary successor digit.
    bool exits;           ///< The local enclosure can leave the comfort interval.
};

/**
 * @brief Represents the competition's monotone box relation without flat IDs.
 *
 * Each room reads its own cell and the sum of its neighbours' cell digits.
 * It uses the transition for its own heater digit. The joint ordinary
 * successors form the Cartesian product of the local digit ranges. For an
 * ordinary source, include the outside state if any local transition exits.
 * The outside state itself is absorbing under every command.
 */
class FactoredAbstraction {
public:
    FactoredAbstraction() noexcept {
        for (int sum = 0; sum < neighbour_sums; ++sum) {
            for (int own = 0; own < cells_per_room; ++own) {
                for (std::size_t heater = 0; heater < heater_levels.size(); ++heater) {
                    table_[sum][own][heater] = enclose_and_map(sum, own, heater);
                }
            }
        }
    }

    /**
     * @brief Looks up a local successor range and exit flag.
     *
     * @pre sum is in [0, 18], own is in [0, 9], and heater is in [0, 2].
     */
    [[nodiscard]]
    const LocalSuccessors& successors(std::size_t sum, std::size_t own,
                                      std::size_t heater) const noexcept {
        return table_[sum][own][heater];
    }

private:
    static LocalSuccessors enclose_and_map(int sum, int own, std::size_t heater) noexcept {
        // Endpoints use units of 1/2000 of a degree. The outward extrema
        // use the lower and upper corners since all state gains are nonnegative.
        constexpr int base = minimum_temperature * cell_units_per_degree;
        constexpr int minimum = base * coefficient_scale;
        constexpr int maximum = maximum_temperature * cell_units_per_degree * coefficient_scale;
        const auto [own_gain, offset] = room_coefficients(heater);
        const int lower = neighbour_gain * (2 * base + sum)
            + own_gain * (base + own) + cell_units_per_degree * offset;
        const int upper = lower + 2 * neighbour_gain + own_gain;
        if (upper < minimum || lower > maximum) {
            return {0, 0, true};
        }

        // A closed interval touching an internal cell boundary includes
        // both incident cells. The physical upper endpoint has one cell.
        const int first = lower <= minimum ? 0 : (lower - minimum - 1) / coefficient_scale;
        const int past_last = std::min(cells_per_room, 1 + (upper - minimum) / coefficient_scale);
        return {static_cast<CellDigit>(first), static_cast<CellDigit>(past_last),
                lower < minimum || upper > maximum};
    }

    using RoomTransitions = std::array<LocalSuccessors, heater_levels.size()>;
    std::array<std::array<RoomTransitions, cells_per_room>, neighbour_sums> table_;
};

/** @brief Owns a full-domain safety certificate and a local heater policy. */
class FactoredSafetyPolicy {
public:
    /**
     * @brief Certifies the maximal domain and derives local allowed heater masks.
     *
     * Every local cell pattern needs a heater with a nonempty range wholly
     * inside the comfort interval. The Cartesian product of the local
     * allowed heaters then preserves the full grid. The common heater mask
     * gives the settings that work on every local pattern.
     */
    [[nodiscard]]
    static Result<FactoredSafetyPolicy> synthesize(
        std::size_t rooms, const FactoredAbstraction& abstraction, StencilExecution execution = {})
    {
        constexpr auto operation = "FactoredSafetyPolicy::synthesize";
        if (rooms < minimum_rooms) {
            return Result<FactoredSafetyPolicy>::failure({
                ErrorCode::invalid_argument, operation, "The thermal ring needs at least three rooms."
            });
        }
        FactoredSafetyPolicy policy(rooms);
        for (std::size_t sum = 0; sum < neighbour_sums; ++sum) {
            for (std::size_t own = 0; own < cells_per_room; ++own) {
                unsigned mask = 0;
                for (std::size_t heater = 0; heater < heater_levels.size(); ++heater) {
                    const auto& reachable = abstraction.successors(sum, own, heater);
                    if (!reachable.exits && reachable.first < reachable.past_last) {
                        mask |= 1u << heater;
                    }
                }
                if (mask == 0) {
                    return Result<FactoredSafetyPolicy>::failure({
                        ErrorCode::unsupported_configuration, operation,
                        "Local transitions cannot certify the full grid."
                    });
                }
                policy.allowed_[sum][own] = static_cast<std::uint8_t>(mask);
                policy.common_ &= mask;
            }
        }
        auto configured = policy.configure_stencil(execution);
        if (!configured) {
            return Result<FactoredSafetyPolicy>::failure(std::move(configured).error());
        }
        return Result<FactoredSafetyPolicy>::success(std::move(policy));
    }

    [[nodiscard]] std::size_t room_count() const noexcept { return rooms_; }

    /** @brief Returns the smallest heater level shared by all local patterns. */
    [[nodiscard]]
    std::optional<Real> common_heater() const noexcept {
        if (common_ == 0) {
            return std::nullopt;
        }
        return heater_levels[std::countr_zero(common_)];
    }

    /**
     * @brief Selects the least heater digit certified for one room.
     * @pre All three input digits are in [0, cells_per_room).
     */
    [[nodiscard]]
    HeaterDigit minimum_heater_digit(CellDigit left, CellDigit own, CellDigit right) const noexcept {
        const unsigned allowed = allowed_[left + right][own];
        return static_cast<HeaterDigit>(std::countr_zero(allowed));
    }

    /**
     * @brief Evaluates independent room commands using the configured kernel.
     * @pre window contains output.size() + 2 valid cell digits, including the
     *      left and right neighbours. Output storage is disjoint from window.
     */
    void evaluate_window_unchecked(std::span<const CellDigit> window,
                                   std::span<HeaterDigit> output) const noexcept;

    /**
     * @brief Replaces the ring's cell digits with its minimum safe heater digits.
     * Checks the entire input before writing. The serial table uses only
     * scalar temporaries. The other execution modes use a fixed-size tile.
     */
    [[nodiscard]]
    Result<void> evaluate_cells_in_place(std::span<CellDigit> cells) const {
        constexpr auto operation = "FactoredSafetyPolicy::evaluate_cells_in_place";
        if (cells.size() != rooms_) {
            return Result<void>::failure({
                ErrorCode::dimension_mismatch, operation, "Expected one cell digit per room."
            });
        }
        if (std::ranges::any_of(cells, [](CellDigit digit) { return digit >= cells_per_room; })) {
            return Result<void>::failure({
                ErrorCode::invalid_argument, operation, "A thermal cell digit must be in [0, 9]."
            });
        }
        if (!serial_table()) {
            evaluate_tiled_in_place(cells);
            return Result<void>::success();
        }
        const CellDigit first = cells.front();
        CellDigit left = cells.back();
        for (std::size_t i = 0; i + 1 < rooms_; ++i) {
            const CellDigit own = cells[i];
            cells[i] = minimum_heater_digit(left, own, cells[i + 1]);
            left = own;
        }
        cells.back() = minimum_heater_digit(left, cells.back(), first);
        return Result<void>::success();
    }

    /**
     * @brief Writes the smallest safe joint command for a concrete observation.
     *
     * The least allowed digit in each room yields the smallest command in
     * the framework's mixed-radix order. All spans have one entry per room.
     * Scratch storage is disjoint from both the observation and the output.
     *
     * @return True when a command was written, false for a finite observation
     *         outside the domain, or an Error for invalid input.
     */
    [[nodiscard]]
    Result<bool> evaluate(ConstVectorView temperatures, std::span<CellDigit> cells,
                          VectorView heaters) const
    {
        constexpr auto operation = "FactoredSafetyPolicy::evaluate";
        if (temperatures.size() != rooms_ || cells.size() != rooms_ || heaters.size() != rooms_) {
            return Result<bool>::failure({
                ErrorCode::dimension_mismatch, operation, "Expected one value per room."
            });
        }
        if (!all_finite(temperatures)) {
            return Result<bool>::failure({
                ErrorCode::invalid_argument, operation, "Temperatures must be finite."
            });
        }
        for (std::size_t i = 0; i < rooms_; ++i) {
            const Real temperature = temperatures[i];
            if (temperature < minimum_temperature || temperature > maximum_temperature) {
                return Result<bool>::success(false);
            }
            cells[i] = temperature_cell(temperature);
        }
        if (!serial_table()) {
            evaluate_tiled_levels(cells, heaters);
            return Result<bool>::success(true);
        }
        for (std::size_t i = 0; i < rooms_; ++i) {
            const auto digit = minimum_heater_digit(cells[i == 0 ? rooms_ - 1 : i - 1],
                cells[i], cells[i + 1 == rooms_ ? 0 : i + 1]);
            heaters[i] = heater_levels[digit];
        }
        return Result<bool>::success(true);
    }

private:
    explicit FactoredSafetyPolicy(std::size_t rooms) noexcept : rooms_(rooms) {}

    Result<void> configure_stencil(StencilExecution execution);
    bool serial_table() const noexcept {
        return execution_.kernel == StencilKernel::table && execution_.workers == 1;
    }
    void evaluate_tiled_in_place(std::span<CellDigit> cells) const noexcept;
    void evaluate_tiled_levels(std::span<const CellDigit> cells, VectorView heaters) const noexcept;

    std::size_t rooms_;
    LocalHeaterMasks allowed_;
    unsigned common_ = (1u << heater_levels.size()) - 1u;
    StencilExecution execution_;
    HeaterThreshold threshold_{};
};

} // namespace symbolic::thermal
