/**
 * @file uniform_grid.hpp
 * @brief Uniform Cartesian grid metadata, cell indexing, and closed bounds.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>
#include <vector>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/discretization/box.hpp>

namespace symbolic {

/// Zero-based cell coordinate along one grid axis.
using CellIndex = std::uint32_t;

/**
 * @brief Describes the uniform subdivision of one coordinate interval.
 *
 * Bounds denote their exact stored Real values. They do not implicitly
 * represent an exact decimal constant or mathematical constant such as pi.
 *
 * @note Validation is performed by UniformGrid::create().
 */
struct GridAxis {
    Real lower;                    ///< Lower endpoint of the coordinate interval.
    Real upper;                    ///< Upper endpoint of the coordinate interval.
    std::uint32_t subdivisions;    ///< Number of equal-length cells along the axis.
    bool periodic = false;         ///< Whether endpoints represent equivalent coordinates.
};

/**
 * @brief Owns validated metadata for a uniform Cartesian grid.
 *
 * Each axis is uniformly subdivided, but subdivision counts and cell widths
 * may differ between axes. Storage grows with the number of dimensions;
 * individual cells are not stored.
 *
 * Cell coordinates are zero-based. Ordinary StateId values are one-based,
 * with the first coordinate varying fastest. StateId{0} is reserved for
 * the outside-domain state and has no ordinary cell geometry.
 *
 * Grid metadata is immutable through the public interface. Quantization,
 * boundary ownership, and periodic normalization are handled separately.
 *
 * @note A moved-from grid must not be queried or copied; it may be destroyed.
 * @note Read-only operations may run concurrently when caller-owned output
 * buffers do not conflict. Moving or destroying the grid requires exclusion
 * of concurrent users.
 */
class UniformGrid {
public:
    /**
     * @brief Validates and copies an axis configuration into an owned grid.
     * @param axes Axis descriptions; the input storage is not retained.
     * @return A validated grid, or an Error describing the failure.
     *
     * Checks that axes is nonempty, bounds are finite and strictly increasing,
     * subdivision counts are positive, and strides and total cell count fit
     * in std::uint64_t. Reports numerical_failure if gradual underflow
     * is unavailable for the bound comparisons.
     *
     * Allocates metadata proportional to axes.size(), including bounded
     * tables of interior boundaries on small axes.
     *
     * @note Resource failures are reported where possible. Constructing the
     * Error itself may allocate, so allocation failure may still propagate.
     */
    [[nodiscard]]
    static Result<UniformGrid> create(
        std::span<const GridAxis> axes);

    /// Copies the owned metadata; may allocate and throw.
    UniformGrid(const UniformGrid&) = default;

    /// Transfers owned metadata without throwing.
    UniformGrid(UniformGrid&&) noexcept = default;

    /// Copy assignment is intentionally unavailable.
    UniformGrid& operator=(const UniformGrid&) = delete;

    /// Move assignment is intentionally unavailable.
    UniformGrid& operator=(UniformGrid&&) = delete;

    /**
     * @brief Returns the number of coordinate axes.
     * @return The grid dimension.
     */
    [[nodiscard]]
    std::size_t dimension() const noexcept {
        return axes_.size();
    }

    /**
     * @brief Returns the total number of ordinary cells.
     * @return The product of all axis subdivision counts.
     * @note The outside-domain state is excluded.
     */
    [[nodiscard]]
    std::uint64_t cell_count() const noexcept {
        return cell_count_;
    }

    /**
     * @brief Provides read-only access to the owned axis descriptions.
     * @return A borrowed view of the grid's axes.
     * @note Treat the view as invalid after the grid is moved or destroyed.
     */
    [[nodiscard]]
    std::span<const GridAxis> axes() const noexcept {
        return {axes_.data(), axes_.size()};
    }

    /**
     * @brief Encodes zero-based cell coordinates as an ordinary StateId.
     * @param coordinates One cell coordinate per axis.
     * @return The encoded identifier, or an Error for invalid input.
     *
     * The first coordinate varies fastest. Each coordinate must be strictly
     * less than its corresponding axis subdivision count.
     *
     * Reports dimension_mismatch for an incorrect coordinate count and
     * invalid_argument for an out-of-range coordinate.
     *
     * @note Does not modify the input or allocate on success.
     */
    [[nodiscard]]
    Result<StateId> encode(
        std::span<const CellIndex> coordinates) const;

    /**
     * @brief Decodes an ordinary StateId into zero-based cell coordinates.
     * @param state Identifier in the inclusive range [1, cell_count()].
     * @param[out] coordinates Caller-owned storage with dimension() elements.
     * @return Success, or an Error for invalid input.
     *
     * Reports dimension_mismatch for an incorrect output size and
     * invalid_identifier for state 0 or an identifier above cell_count().
     * Validation failures leave the output unchanged.
     *
     * @note Does not allocate on success.
     */
    [[nodiscard]]
    Result<void> decode(
        StateId state,
        std::span<CellIndex> coordinates) const;

    /**
     * @brief Computes conservative bounds enclosing a cell's exact closure.
     * @param state Identifier in the inclusive range [1, cell_count()].
     * @param[out] output Caller-owned lower and upper endpoint buffers.
     * @return Success when the output is certified, or an Error.
     *
     * Both output vectors must contain dimension() elements. Invalid sizes
     * and identifiers are reported as dimension_mismatch and
     * invalid_identifier, respectively.
     *
     * The mathematical cell is defined by the configured endpoints and
     * subdivision counts. Numerical lower bounds must not exceed its exact
     * lower endpoints, and numerical upper bounds must not fall below its
     * exact upper endpoints.
     *
     * Periodic bounds are expressed before wrapping. The returned closed
     * box does not determine ownership of shared cell boundaries.
     *
     * @pre The lower and upper output buffers do not overlap.
     * @note Output contents are unspecified on failure and must not be used
     * as certified bounds.
     * @note Does not allocate on success.
     */
    [[nodiscard]]
    Result<void> cell_bounds(
        StateId state,
        MutableBoxView output) const;

private:
    static constexpr auto uncached = std::numeric_limits<std::size_t>::max();

    struct AxisMetadata {
        std::uint64_t stride;
        std::size_t boundary_offset = uncached;
    };

    struct BoundaryBounds {
        Real lower;
        Real upper;
    };

    UniformGrid(
        std::vector<GridAxis> axes,
        std::vector<AxisMetadata> metadata,
        std::uint64_t cell_count) noexcept;

    void cache_small_axes();

    std::vector<GridAxis> axes_;
    std::vector<AxisMetadata> metadata_;
    std::uint64_t cell_count_;
    std::vector<BoundaryBounds> boundary_bounds_;
    std::pair<int, unsigned> boundary_rounding_{-1, 0};
};

} // namespace symbolic
