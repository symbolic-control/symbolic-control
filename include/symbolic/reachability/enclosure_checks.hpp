/**
 * @file enclosure_checks.hpp
 * @brief Request validation shared by the box-enclosure providers.
 */

#pragma once

#include <cstddef>

#include <symbolic/core/certified_numerics.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/discretization/box.hpp>

namespace symbolic::detail {

/** @brief Dimensions an enclosure request must match. */
struct EnclosureDimensions {
    std::size_t state;        ///< State-box and output elements.
    std::size_t command;      ///< Command elements.
    std::size_t disturbance;  ///< Disturbance-box elements.
};

/**
 * @brief Checks an enclose() request against the common evaluation contract.
 *
 * @param operation Name reported in any error.
 * @param expected Dimensions of the enclosure provider.
 * @param state_box Closed box of possible current states.
 * @param command Fixed concrete command.
 * @param disturbance_box Closed box of possible disturbances.
 * @param output Destination for the enclosing bounds.
 * @return Success or an Error.
 *
 * Reports, in this order:
 * - ErrorCode::dimension_mismatch for incorrect buffer dimensions.
 * - ErrorCode::invalid_argument for nonfinite input values.
 * - ErrorCode::invalid_bounds for reversed input bounds.
 *
 * Finiteness comes before ordering because comparisons with NaN are
 * always false, so the ordering check alone cannot detect it.
 *
 * @note Does not allocate on success.
 */
[[nodiscard]]
inline Result<void> validate_enclosure_request(
    const char* operation,
    EnclosureDimensions expected,
    BoxView state_box,
    ConstVectorView command,
    BoxView disturbance_box,
    MutableBoxView output)
{
    if (state_box.lower.size() != expected.state ||
        state_box.upper.size() != expected.state ||
        command.size() != expected.command ||
        disturbance_box.lower.size() != expected.disturbance ||
        disturbance_box.upper.size() != expected.disturbance ||
        output.lower.size() != expected.state ||
        output.upper.size() != expected.state) {
        return Result<void>::failure({
            ErrorCode::dimension_mismatch,
            operation,
            "An input or output buffer has the wrong dimension."
        });
    }

    if (!all_finite(state_box.lower) ||
        !all_finite(state_box.upper) ||
        !all_finite(command) ||
        !all_finite(disturbance_box.lower) ||
        !all_finite(disturbance_box.upper)) {
        return Result<void>::failure({
            ErrorCode::invalid_argument,
            operation,
            "Box bounds and command values must be finite."
        });
    }

    if (!bounds_ordered(state_box.lower, state_box.upper) ||
        !bounds_ordered(disturbance_box.lower, disturbance_box.upper)) {
        return Result<void>::failure({
            ErrorCode::invalid_bounds,
            operation,
            "Every lower bound must not exceed its upper bound."
        });
    }

    return Result<void>::success();
}

} // namespace symbolic::detail
