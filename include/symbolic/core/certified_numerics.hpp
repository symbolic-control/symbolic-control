/**
 * @file certified_numerics.hpp
 * @brief Outward-rounded arithmetic and finiteness checks for certified code.
 *
 * The rounding policy and its soundness argument are documented in
 * docs/numerical-implementation.md.
 */

#pragma once

#include <bit>
#include <cfenv>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>

#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
#include <xmmintrin.h>
#endif

#include <symbolic/core/views.hpp>

// The proof needs a correctly rounded operation and working finite checks.
#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0) || \
    defined(__ASSOCIATIVE_MATH__) || defined(__RECIPROCAL_MATH__)
#error "Certified numerics require IEEE arithmetic without unsafe math optimizations."
#endif

namespace symbolic {

static_assert(
    std::numeric_limits<Real>::is_iec559,
    "Certified numerics require IEEE 754 binary floating point.");

static_assert(
    FLT_EVAL_METHOD == 0,
    "Certified numerics require evaluation in the declared type.");

/** @brief Checks that the calling thread computes with gradual underflow. */
[[nodiscard]]
inline bool has_gradual_underflow() noexcept
{
#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
    constexpr unsigned flush_to_zero = 1u << 15;
    constexpr unsigned denormals_are_zero = 1u << 6;
    return (_mm_getcsr() & (flush_to_zero | denormals_are_zero)) == 0;
#else
    // Volatile inputs require the operations to use the runtime environment.
    // The first product is tiny and inexact. The second is normal only if
    // the subnormal operand is honored.
    constexpr Real normal = std::numeric_limits<Real>::min();
    constexpr Real subnormal = std::numeric_limits<Real>::denorm_min();
    const volatile Real minimum_normal = normal;
    const volatile Real minimum_subnormal = subnormal;
    const volatile Real fraction = Real{0.1};
    return minimum_normal * fraction > Real{0}
        && minimum_subnormal * (normal / subnormal) == normal;
#endif
}

namespace detail {

// SSE rounding can be set independently of the mode reported by fegetround().
[[nodiscard]]
inline std::pair<int, unsigned> rounding_configuration() noexcept
{
#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
    return {std::fegetround(), _mm_getcsr() & _MM_ROUND_MASK};
#else
    return {std::fegetround(), 0};
#endif
}

template<bool Up, class Float>
[[nodiscard]]
inline Float step_toward_infinity(Float value) noexcept
{
    if constexpr (sizeof(Float) == sizeof(std::uint64_t) &&
                  std::numeric_limits<Float>::is_iec559 &&
                  std::numeric_limits<Float>::radix == 2 &&
                  std::numeric_limits<Float>::digits == 53 &&
                  std::numeric_limits<Float>::min_exponent == -1021 &&
                  std::numeric_limits<Float>::max_exponent == 1024) {
        if constexpr (std::bit_cast<std::uint64_t>(Float{1}) == 0x3ff0000000000000ULL) {
            constexpr auto sign = std::uint64_t{1} << 63;
            constexpr std::uint64_t exponent = 0x7ff0000000000000ULL;
            const auto bits = std::bit_cast<std::uint64_t>(value);
            // The bit pattern increases with magnitude for normal numbers.
            const bool decrement = ((bits & sign) != 0) == Up;
            const auto adjacent = decrement ? bits - 1 : bits + 1;
            const auto from_exponent = bits & exponent;
            const auto to_exponent = adjacent & exponent;
            if (from_exponent != 0 && from_exponent != exponent &&
                to_exponent != 0 && to_exponent != exponent) {
                return std::bit_cast<Float>(adjacent);
            }
        }
    }

    // Preserve the standard operation's behavior on all exceptional steps.
    constexpr auto infinity = std::numeric_limits<Float>::infinity();
    return std::nextafter(value, Up ? infinity : -infinity);
}

} // namespace detail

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
 * @pre Operands are finite, divisors are nonzero, and the calling thread
 *      uses IEEE arithmetic with gradual underflow.
 *
 * @note Results can be infinite after overflow, so callers must check
 *       finiteness before using a result as a certified bound. Stepping
 *       toward zero from an infinite result yields the largest finite
 *       value, which remains a valid bound.
 * @note Underflow needs no special handling: the step leaves zero.
 * @note The bounds hold in each IEEE rounding direction. These functions
 *       do not change the rounding mode or the underflow configuration.
 */
///@{

/** @brief Returns the next representable value above value. */
[[nodiscard]]
inline Real step_up(Real value) noexcept
{
    return detail::step_toward_infinity<true>(value);
}

/** @brief Returns the next representable value below value. */
[[nodiscard]]
inline Real step_down(Real value) noexcept
{
    return detail::step_toward_infinity<false>(value);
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
