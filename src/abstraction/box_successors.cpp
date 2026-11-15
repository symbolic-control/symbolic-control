#include <symbolic/abstraction/box_successors.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <symbolic/core/certified_numerics.hpp>

namespace symbolic {

namespace {

// Geometry is measured in cell units along each axis:
//
//     t(v) = subdivisions * (v - lower) / (upper - lower).
//
// Closed cell j is then exactly t in [j, j + 1], and one period of a
// periodic axis is exactly `subdivisions` units. Comparing a box against
// cells becomes comparing t against integers, and periodic wrapping
// becomes integer arithmetic, so neither needs rounded cell boundaries.
//
// A closed cell m touches [t_low, t_high] exactly when
//
//     m <= t_high and m + 1 >= t_low,
//
// which gives the range ceil(t_low) - 1 <= m <= floor(t_high). A value
// exactly on a boundary therefore selects both neighbouring cells, as the
// closed-cell relation requires.
//
// Bounds below only ever widen [t_low, t_high], so a cell can be retained
// without being touched but can never be lost.

/** @brief Returns a lower bound on t(value). */
Real position_lower_bound(const GridAxis& axis, Real value) noexcept
{
    const Real scaled = mul_down(
        sub_down(value, axis.lower),
        axis.subdivisions);

    // Dividing by the largest width minimizes a nonnegative numerator;
    // a negative numerator is minimized by the smallest width.
    const Real width = scaled >= 0
        ? sub_up(axis.upper, axis.lower)
        : sub_down(axis.upper, axis.lower);

    return div_down(scaled, width);
}

/** @brief Returns an upper bound on t(value). */
Real position_upper_bound(const GridAxis& axis, Real value) noexcept
{
    const Real scaled = mul_up(
        sub_up(value, axis.lower),
        axis.subdivisions);

    const Real width = scaled >= 0
        ? sub_down(axis.upper, axis.lower)
        : sub_up(axis.upper, axis.lower);

    return div_up(scaled, width);
}

/** @brief Represents one inclusive interval of cells. */
AxisSuccessors single_interval(CellIndex first, CellIndex last) noexcept
{
    AxisSuccessors successors;
    successors.intervals[0] = {first, last};
    successors.count = 1;
    return successors;
}

/** @brief Represents every cell of the axis. */
AxisSuccessors all_cells(const GridAxis& axis) noexcept
{
    return single_interval(0, axis.subdivisions - 1);
}

/**
 * @brief Maps one nonperiodic axis.
 *
 * @param[out] exits Set when the box may leave the axis interval.
 *
 * Exit tests compare stored values directly. They are exact, because the
 * axis endpoints denote their stored values, so no rounding is involved.
 */
AxisSuccessors map_nonperiodic_axis(
    const GridAxis& axis,
    Real lower,
    Real upper,
    bool& exits) noexcept
{
    exits = lower < axis.lower || upper > axis.upper;

    if (upper < axis.lower || lower > axis.upper) {
        return AxisSuccessors{};
    }

    const Real low = position_lower_bound(axis, lower);
    const Real high = position_upper_bound(axis, upper);

    // Enclosures are not clipped, so these positions can lie far outside the
    // axis, or be infinite after overflow. Clamp while still floating point:
    // converting an out-of-range double to an integer is undefined behavior.
    // They cannot be NaN: the box meets the axis, which fixes the sign of
    // each numerator so that 0 / 0 and infinity / infinity cannot arise.
    const Real final_cell = axis.subdivisions - 1;

    return single_interval(
        static_cast<CellIndex>(
            std::clamp(std::ceil(low) - 1, Real{0}, final_cell)),
        static_cast<CellIndex>(
            std::clamp(std::floor(high), Real{0}, final_cell)));
}

/**
 * @brief Maps one periodic axis.
 *
 * Unwrapped cell positions are reduced modulo the subdivision count. A
 * range crossing the seam splits into two intervals. Periodic wrapping
 * never produces an exit.
 */
AxisSuccessors map_periodic_axis(
    const GridAxis& axis,
    Real lower,
    Real upper) noexcept
{
    const Real low = position_lower_bound(axis, lower);
    const Real high = position_upper_bound(axis, upper);

    // Integers are exactly representable, and convert safely to int64,
    // only below this magnitude. The comparison also rejects NaN.
    constexpr Real exact_integer_limit = 0x1p52;

    if (!(std::fabs(low) < exact_integer_limit &&
          std::fabs(high) < exact_integer_limit)) {
        return all_cells(axis);
    }

    const auto first = static_cast<std::int64_t>(std::ceil(low)) - 1;
    const auto last = static_cast<std::int64_t>(std::floor(high));
    const std::int64_t count = last - first + 1;
    const std::int64_t subdivisions = axis.subdivisions;

    if (count >= subdivisions) {
        return all_cells(axis);
    }

    // The % operator keeps the sign of its left operand.
    const std::int64_t start =
        (first % subdivisions + subdivisions) % subdivisions;

    const std::int64_t end = start + count - 1;

    if (end < subdivisions) {
        return single_interval(
            static_cast<CellIndex>(start),
            static_cast<CellIndex>(end));
    }

    // count < subdivisions leaves at least one cell between the two
    // pieces, so they are disjoint and nonadjacent as required.
    AxisSuccessors successors;
    successors.intervals[0] = {
        0,
        static_cast<CellIndex>(end - subdivisions)
    };
    successors.intervals[1] = {
        static_cast<CellIndex>(start),
        static_cast<CellIndex>(subdivisions - 1)
    };
    successors.count = 2;
    return successors;
}

} // namespace

Result<BoxSuccessorsView> BoxSuccessorMapper::map(
    BoxView reachable_box,
    std::span<AxisSuccessors> output) const
{
    using Output = Result<BoxSuccessorsView>;

    const std::span<const GridAxis> axes = grid_->axes();

    if (reachable_box.lower.size() != axes.size() ||
        reachable_box.upper.size() != axes.size() ||
        output.size() != axes.size()) {
        return Output::failure({
            ErrorCode::dimension_mismatch,
            "BoxSuccessorMapper::map",
            "The box or output size does not match the grid dimension."
        });
    }

    if (!all_finite(reachable_box.lower) ||
        !all_finite(reachable_box.upper)) {
        return Output::failure({
            ErrorCode::invalid_argument,
            "BoxSuccessorMapper::map",
            "Reachable-box bounds must be finite."
        });
    }

    if (!bounds_ordered(reachable_box.lower, reachable_box.upper)) {
        return Output::failure({
            ErrorCode::invalid_bounds,
            "BoxSuccessorMapper::map",
            "Every lower bound must not exceed its upper bound."
        });
    }

    bool includes_outside = false;

    for (std::size_t i = 0; i < axes.size(); ++i) {
        const Real lower = reachable_box.lower[i];
        const Real upper = reachable_box.upper[i];

        if (axes[i].periodic) {
            output[i] = map_periodic_axis(axes[i], lower, upper);
        } else {
            bool exits = false;
            output[i] = map_nonperiodic_axis(axes[i], lower, upper, exits);
            includes_outside = includes_outside || exits;
        }
    }

    return Output::success(
        BoxSuccessorsView{*grid_, output, includes_outside});
}

} // namespace symbolic
