#include <symbolic/discretization/uniform_grid.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <new>
#include <stdexcept>
#include <utility>

#include <symbolic/core/certified_numerics.hpp>

namespace symbolic {

UniformGrid::UniformGrid(
    std::vector<GridAxis> axes,
    std::vector<std::uint64_t> strides,
    std::uint64_t cell_count) noexcept
    : axes_(std::move(axes)),
      strides_(std::move(strides)),
      cell_count_(cell_count) {}

Result<UniformGrid> UniformGrid::create(
    std::span<const GridAxis> axes)
{
    if (axes.empty()) {
        return Result<UniformGrid>::failure({
            ErrorCode::invalid_argument,
            "UniformGrid::create",
            "The grid must have at least one axis."
        });
    }

    constexpr auto max_count =
        std::numeric_limits<std::uint64_t>::max();

    std::uint64_t count = 1;

    for (const GridAxis& axis : axes) {
        if (!std::isfinite(axis.lower) ||
            !std::isfinite(axis.upper) ||
            axis.lower >= axis.upper) {
            return Result<UniformGrid>::failure({
                ErrorCode::invalid_bounds,
                "UniformGrid::create",
                "Axis bounds must be finite and strictly increasing."
            });
        }

        if (axis.subdivisions == 0) {
            return Result<UniformGrid>::failure({
                ErrorCode::invalid_argument,
                "UniformGrid::create",
                "Each axis must have at least one subdivision."
            });
        }

        if (count > max_count / axis.subdivisions) {
            return Result<UniformGrid>::failure({
                ErrorCode::arithmetic_overflow,
                "UniformGrid::create",
                "The cell count exceeds the StateId range."
            });
        }

        count *= axis.subdivisions;
    }

    try {
        std::vector<GridAxis> owned_axes(axes.begin(), axes.end());
        std::vector<std::uint64_t> strides(axes.size());

        std::uint64_t stride = 1;

        for (std::size_t i = 0; i < axes.size(); ++i) {
            strides[i] = stride;
            stride *= axes[i].subdivisions;
        }

        return Result<UniformGrid>::success(
            UniformGrid{
                std::move(owned_axes),
                std::move(strides),
                count
            });
    } catch (const std::bad_alloc&) {
        return Result<UniformGrid>::failure({
            ErrorCode::resource_exhausted,
            "UniformGrid::create",
            "Unable to allocate grid metadata."
        });
    } catch (const std::length_error&) {
        return Result<UniformGrid>::failure({
            ErrorCode::resource_exhausted,
            "UniformGrid::create",
            "Grid metadata exceeds container capacity."
        });
    }
}

Result<StateId> UniformGrid::encode(
    std::span<const CellIndex> coordinates) const
{
    if (coordinates.size() != dimension()) {
        return Result<StateId>::failure({
            ErrorCode::dimension_mismatch,
            "UniformGrid::encode",
            "Coordinate count does not match the grid dimension."
        });
    }

    std::uint64_t offset = 0;

    for (std::size_t i = 0; i < dimension(); ++i) {
        if (coordinates[i] >= axes_[i].subdivisions) {
            return Result<StateId>::failure({
                ErrorCode::invalid_argument,
                "UniformGrid::encode",
                "A cell coordinate is outside its axis range."
            });
        }

        offset +=
            static_cast<std::uint64_t>(coordinates[i]) * strides_[i];
    }

    // Valid coordinates guarantee offset <= cell_count_ - 1.
    return Result<StateId>::success(StateId{offset + 1});
}

Result<void> UniformGrid::decode(
    StateId state,
    std::span<CellIndex> coordinates) const
{
    if (coordinates.size() != dimension()) {
        return Result<void>::failure({
            ErrorCode::dimension_mismatch,
            "UniformGrid::decode",
            "Output size does not match the grid dimension."
        });
    }

    if (state.value == 0 || state.value > cell_count_) {
        return Result<void>::failure({
            ErrorCode::invalid_identifier,
            "UniformGrid::decode",
            "The identifier does not designate an ordinary grid cell."
        });
    }

    // All validation precedes writes to the output.
    std::uint64_t remaining = state.value - 1;

    for (std::size_t i = 0; i < dimension(); ++i) {
        const auto subdivisions = axes_[i].subdivisions;

        coordinates[i] =
            static_cast<CellIndex>(remaining % subdivisions);

        remaining /= subdivisions;
    }

    return Result<void>::success();
}

Result<void> UniformGrid::cell_bounds(
    StateId state,
    MutableBoxView output) const
{
    constexpr auto operation = "UniformGrid::cell_bounds";
    if (output.lower.size() != dimension() ||
        output.upper.size() != dimension()) {
        return Result<void>::failure({
            ErrorCode::dimension_mismatch, operation,
            "Both output sizes must match the grid dimension."
        });
    }
    if (state.value == 0 || state.value > cell_count_) {
        return Result<void>::failure({
            ErrorCode::invalid_identifier, operation,
            "The identifier does not designate an ordinary grid cell."
        });
    }
    if (!has_gradual_underflow()) {
        return Result<void>::failure({
            ErrorCode::numerical_failure, operation,
            "Cell bounds require gradual floating-point underflow."
        });
    }

    std::uint64_t remaining = state.value - 1;
    for (std::size_t i = 0; i < dimension(); ++i) {
        const GridAxis& axis = axes_[i];
        const auto lower_index = static_cast<CellIndex>(remaining % axis.subdivisions);
        const CellIndex upper_index = lower_index + 1;
        remaining /= axis.subdivisions;

        const auto subdivisions = static_cast<Real>(axis.subdivisions);
        Real lower = axis.lower;
        if (lower_index != 0) {
            const Real width = sub_down(axis.upper, axis.lower);
            const Real fraction = div_down(static_cast<Real>(lower_index), subdivisions);
            lower = std::max(axis.lower, add_down(axis.lower, mul_down(width, fraction)));
        }

        Real upper = axis.upper;
        if (upper_index != axis.subdivisions) {
            const Real width = sub_up(axis.upper, axis.lower);
            if (std::isfinite(width)) {
                const Real fraction = div_up(static_cast<Real>(upper_index), subdivisions);
                const Real offset = mul_up(width, fraction);
                if (std::isfinite(offset)) {
                    upper = std::min(axis.upper, add_up(axis.lower, offset));
                }
            }
            // The domain endpoint remains a certified upper bound after overflow.
        }

        output.lower[i] = lower;
        output.upper[i] = upper;
    }
    return Result<void>::success();
}

} // namespace symbolic
