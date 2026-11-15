/**
 * @file certified_numerics.hpp
 * @brief Outward-rounded arithmetic and finiteness checks for certified code.
 *
 * The rounding policy and its soundness argument are documented in
 * docs/numerical-implementation.md.
 */

#pragma once

#include <cfloat>
#include <cmath>
#include <cstddef>
#include <limits>

#include <symbolic/core/views.hpp>

// -ffast-math assumes that NaN and infinity never occur and removes the
// checks below, so certified results cannot be produced under it.
#ifdef __FAST_MATH__
#error "Certified numerics are incompatible with -ffast-math and -Ofast."
#endif

namespace symbolic {

static_assert(
    std::numeric_limits<Real>::is_iec559,
    "Certified numerics require IEEE 754 binary floating point.");

static_assert(
    FLT_EVAL_METHOD == 0,
    "Certified numerics require evaluation in the declared type.");

/**
 * @name Outward-rounded arithmetic
 *
 * Each function performs exactly one IEEE 754 operation and then moves
 * one representable value in the requested direction.
 *
 * An IEEE 754 result is one of the two representable values around the
 * exact result, in every rounding mode. One step outward therefore
 * passes the exact result:
 *
 *     *_down(a, b) <= exact result <= *_up(a, b).
 *
 * This holds for a single operation only. Stepping once around a longer
 * expression is not sound, because earlier errors can be arbitrarily
 * amplified. Compose these functions instead.
 *
 * The bound may be one step looser than necessary, even when the
 * operation was exact. This is deliberate: the proof stays one line.
 *
 * @pre Operands are finite, and divisors are nonzero.
 *
 * @note Results can be infinite after overflow, so callers must check
 *       finiteness before using a result as a certified bound. Stepping
 *       toward zero from an infinite result yields the largest finite
 *       value, which remains a valid bound.
 * @note Underflow needs no special handling: the step leaves zero.
 * @note Independent of the rounding mode and of any floating-point
 *       environment state, so these functions are safe in parallel code.
 */
///@{

/** @brief Returns the next representable value above value. */
[[nodiscard]]
inline Real step_up(Real value) noexcept
{
    return std::nextafter(value, std::numeric_limits<Real>::infinity());
}

/** @brief Returns the next representable value below value. */
[[nodiscard]]
inline Real step_down(Real value) noexcept
{
    return std::nextafter(value, -std::numeric_limits<Real>::infinity());
}

/** @brief Returns an upper bound on the exact value of a + b. */
[[nodiscard]]
inline Real add_up(Real a, Real b) noexcept
{
    return step_up(a + b);
}

/** @brief Returns a lower bound on the exact value of a + b. */
[[nodiscard]]
inline Real add_down(Real a, Real b) noexcept
{
    return step_down(a + b);
}

/** @brief Returns an upper bound on the exact value of a - b. */
[[nodiscard]]
inline Real sub_up(Real a, Real b) noexcept
{
    return step_up(a - b);
}

/** @brief Returns a lower bound on the exact value of a - b. */
[[nodiscard]]
inline Real sub_down(Real a, Real b) noexcept
{
    return step_down(a - b);
}

/** @brief Returns an upper bound on the exact value of a * b. */
[[nodiscard]]
inline Real mul_up(Real a, Real b) noexcept
{
    return step_up(a * b);
}

/** @brief Returns a lower bound on the exact value of a * b. */
[[nodiscard]]
inline Real mul_down(Real a, Real b) noexcept
{
    return step_down(a * b);
}

/** @brief Returns an upper bound on the exact value of a / b. */
[[nodiscard]]
inline Real div_up(Real a, Real b) noexcept
{
    return step_up(a / b);
}

/** @brief Returns a lower bound on the exact value of a / b. */
[[nodiscard]]
inline Real div_down(Real a, Real b) noexcept
{
    return step_down(a / b);
}

///@}

/** @brief Returns whether every element of values is finite. */
[[nodiscard]]
inline bool all_finite(ConstVectorView values) noexcept
{
    for (Real value : values) {
        if (!std::isfinite(value)) {
            return false;
        }
    }

    return true;
}

/**
 * @brief Returns whether lower[i] <= upper[i] in every dimension.
 *
 * @pre Both vectors have the same size and contain no NaN. Comparisons
 *      with NaN are always false, so check finiteness first.
 */
[[nodiscard]]
inline bool bounds_ordered(
    ConstVectorView lower,
    ConstVectorView upper) noexcept
{
    for (std::size_t i = 0; i < lower.size(); ++i) {
        if (lower[i] > upper[i]) {
            return false;
        }
    }

    return true;
}

} // namespace symbolic
