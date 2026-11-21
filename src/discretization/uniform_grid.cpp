#include <symbolic/discretization/uniform_grid.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <new>
#include <stdexcept>
#include <utility>

#include <symbolic/core/certified_numerics.hpp>
#include <symbolic/discretization/detail/mixed_radix.hpp>

namespace symbolic {

namespace {

constexpr CellIndex max_cached_subdivisions = 64;

// The callers handle the exact domain endpoints directly.
Real lower_boundary(const GridAxis& axis, Real width, CellIndex index) noexcept
{
    const Real fraction = div_down(index, axis.subdivisions);
    return std::max(axis.lower, add_down(axis.lower, mul_down(width, fraction)));
}

Real upper_boundary(const GridAxis& axis, Real width, CellIndex index) noexcept
{
    if (std::isfinite(width)) {
        const Real fraction = div_up(index, axis.subdivisions);
        const Real offset = mul_up(width, fraction);
        if (std::isfinite(offset)) {
            return std::min(axis.upper, add_up(axis.lower, offset));
        }
    }
    // The domain endpoint remains a finite upper bound after overflow.
    return axis.upper;
}

} // namespace

UniformGrid::UniformGrid(
    std::vector<GridAxis> axes,
    std::vector<AxisMetadata> metadata,
    std::uint64_t cell_count) noexcept
    : axes_(std::move(axes)),
      metadata_(std::move(metadata)),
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

    if (!has_gradual_underflow()) {
        return Result<UniformGrid>::failure({
            ErrorCode::numerical_failure,
            "UniformGrid::create",
            "Grid validation requires gradual floating-point underflow."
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
        std::vector<AxisMetadata> metadata(axes.size());

        std::uint64_t stride = 1;

        for (std::size_t i = 0; i < axes.size(); ++i) {
            metadata[i].stride = stride;
            stride *= axes[i].subdivisions;
        }

        UniformGrid grid{std::move(owned_axes), std::move(metadata), count};
        grid.cache_small_axes();
        return Result<UniformGrid>::success(std::move(grid));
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

void UniformGrid::cache_small_axes()
{
    std::size_t count = 0;
    for (const GridAxis& axis : axes_) {
        if (axis.subdivisions <= max_cached_subdivisions) {
            const auto interior = axis.subdivisions - 1;
            if (interior > boundary_bounds_.max_size() - count) {
                return;
            }
            count += interior;
        }
    }

    if (count == 0) {
        return;
    }
    const auto rounding = detail::rounding_configuration();
    if (rounding.first < 0) {
        return;
    }

    try {
        boundary_bounds_.resize(count);
    } catch (const std::bad_alloc&) {
        return; // The unbuffered calculation can still serve every cell.
    }

    boundary_rounding_ = rounding;
    std::size_t offset = 0;
    for (std::size_t i = 0; i < axes_.size(); ++i) {
        const GridAxis& axis = axes_[i];
        if (axis.subdivisions == 1 || axis.subdivisions > max_cached_subdivisions) {
            continue;
        }

        metadata_[i].boundary_offset = offset;
        const Real width_down = sub_down(axis.upper, axis.lower);
        const Real width_up = sub_up(axis.upper, axis.lower);
        for (CellIndex index = 1; index < axis.subdivisions; ++index) {
            boundary_bounds_[offset++] = {
                lower_boundary(axis, width_down, index),
                upper_boundary(axis, width_up, index)
            };
        }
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
            static_cast<std::uint64_t>(coordinates[i]) * metadata_[i].stride;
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
    detail::decode_mixed_radix(
        state.value - 1, cell_count_, dimension(),
        [this](std::size_t i) { return axes_[i].subdivisions; },
        [coordinates](std::size_t i, std::uint64_t digit) {
            coordinates[i] = static_cast<CellIndex>(digit);
        });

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

    const bool use_cache = !boundary_bounds_.empty() &&
        detail::rounding_configuration() == boundary_rounding_;
    const auto write_bounds = [&](std::size_t i, std::uint64_t digit) {
        const GridAxis& axis = axes_[i];
        const auto lower_index = static_cast<CellIndex>(digit);
        const CellIndex upper_index = lower_index + 1;
        const auto offset = metadata_[i].boundary_offset;

        Real lower = axis.lower;
        Real upper = axis.upper;
        if (use_cache && offset != uncached) {
            if (lower_index != 0) {
                lower = boundary_bounds_[offset + lower_index - 1].lower;
            }
            if (upper_index != axis.subdivisions) {
                upper = boundary_bounds_[offset + upper_index - 1].upper;
            }
        } else {
            if (lower_index != 0) {
                lower = lower_boundary(
                    axis, sub_down(axis.upper, axis.lower), lower_index);
            }
            if (upper_index != axis.subdivisions) {
                upper = upper_boundary(
                    axis, sub_up(axis.upper, axis.lower), upper_index);
            }
        }
        output.lower[i] = lower;
        output.upper[i] = upper;
    };
    detail::decode_mixed_radix(
        state.value - 1, cell_count_, dimension(),
        [this](std::size_t i) { return axes_[i].subdivisions; },
        write_bounds);
    return Result<void>::success();
}

} // namespace symbolic
