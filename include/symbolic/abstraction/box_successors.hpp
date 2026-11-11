/**
 * @file box_successors.hpp
 * @brief Compact symbolic successors obtained from a reachable box.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include <symbolic/core/result.hpp>
#include <symbolic/discretization/box.hpp>
#include <symbolic/discretization/uniform_grid.hpp>

namespace symbolic {

/**
 * @brief Inclusive interval of zero-based cell coordinates.
 *
 * A valid interval satisfies:
 *
 *     first <= last < axis.subdivisions.
 *
 * @note This structure performs no validation.
 */
struct CellIndexInterval {
    CellIndex first;
    CellIndex last;
};

/**
 * @brief Ordinary successor coordinates along one grid axis.
 *
 * Only intervals[0] through intervals[count - 1] are active.
 *
 * Valid representations have:
 * - count between zero and two.
 * - Valid inclusive intervals.
 * - Intervals sorted by first coordinate.
 * - No overlapping or adjacent intervals.
 *
 * A count of zero means no ordinary successor on this axis.
 * Two intervals can represent a periodic seam crossing.
 *
 * @note Unused array entries have no semantic meaning.
 */
struct AxisSuccessors {
    std::array<CellIndexInterval, 2> intervals{};
    std::uint8_t count = 0;
};

/**
 * @brief Borrowed compact representation of symbolic successors.
 *
 * Ordinary successors are the Cartesian product of the coordinate
 * sets in axes, encoded using grid.
 *
 * If any axis has count == 0, there are no ordinary successors.
 * The outside state is included independently.
 *
 * @note axes.size() must equal grid.dimension().
 * @note The grid and axis storage must remain valid throughout use.
 * @note Reusing or modifying axis storage changes this view's data.
 * @note This representation does not enumerate or own StateIds.
 */
struct BoxSuccessorsView {
    const UniformGrid& grid;
    std::span<const AxisSuccessors> axes;
    bool includes_outside;
};

/**
 * @brief Maps a closed reachable box to compact symbolic successors.
 *
 * For an input box Y, the ordinary successor relation is based on
 * intersection between the periodically normalized Y and normalized
 * closed grid cells.
 *
 * Closed-cell intersection deliberately includes both adjacent cells
 * when Y touches an internal boundary.
 *
 * This differs from point quantization, which chooses a unique owner.
 * No quantizer boundary policy is used here.
 *
 * @note Borrows the grid. The grid must outlive the mapper and all
 *       returned views and must not be moved while borrowed.
 * @note Concurrent calls require independent output buffers.
 */
class BoxSuccessorMapper {
public:
    /**
     * @brief Binds an existing validated grid.
     *
     * @pre grid has not been moved from.
     *
     * @note Does not allocate.
     */
    explicit BoxSuccessorMapper(const UniformGrid& grid) noexcept
        : grid_(&grid) {}

    /// @brief Prevents borrowing a temporary grid.
    BoxSuccessorMapper(UniformGrid&&) = delete;

    /// @brief Prevents borrowing a const temporary grid.
    BoxSuccessorMapper(const UniformGrid&&) = delete;

    BoxSuccessorMapper(const BoxSuccessorMapper&) = default;
    BoxSuccessorMapper(BoxSuccessorMapper&&) noexcept = default;

    BoxSuccessorMapper& operator=(const BoxSuccessorMapper&) = delete;
    BoxSuccessorMapper& operator=(BoxSuccessorMapper&&) = delete;

    /** @brief Returns the borrowed grid. */
    [[nodiscard]]
    const UniformGrid& grid() const noexcept {
        return *grid_;
    }

    /**
     * @brief Computes a conservative compact successor set.
     *
     * @param reachable_box Closed one-step reachable-set enclosure,
     *                      expressed before periodic normalization.
     * @param output Caller-owned axis storage with dimension() entries.
     * @return A view referencing output, or an Error.
     *
     * Nonperiodic axes:
     * - Determine all closed cell intervals intersecting the input.
     * - Record possible domain exits before restricting ordinary
     *   successors to the grid.
     * - Merely touching a domain endpoint does not constitute an exit.
     *
     * Periodic axes:
     * - Normalize the entire interval as a set.
     * - Account for intervals crossing the periodic seam.
     * - Include every cell if the interval spans a full period.
     * - Include both seam-adjacent cells when the normalized set
     *   contains the seam, according to closed-cell geometry.
     * - Periodic wrapping alone never introduces outside_state.
     *
     * On success:
     * - Every exact closed-cell intersection is represented.
     * - Every possible nonperiodic exit is represented.
     * - Every output axis satisfies the AxisSuccessors invariants.
     * - The complete successor set is nonempty.
     * - No allocation occurs.
     *
     * Numerical uncertainty may add successors but must not remove
     * any required successor. In particular, uncertain exclusion of
     * outside_state must retain it.
     *
     * An implementation may conservatively expand an axis range,
     * up to all cells, when a tighter classification cannot be
     * certified. The resulting relation is the relation against
     * which synthesis guarantees are established.
     *
     * Reported errors:
     * - ErrorCode::dimension_mismatch for incorrect buffer dimensions.
     * - ErrorCode::invalid_argument for nonfinite bounds.
     * - ErrorCode::invalid_bounds for reversed bounds.
     * - ErrorCode::numerical_failure if no supported conservative
     *   representation can be produced.
     *
     * @pre Output storage does not overlap input bound storage.
     *
     * @note On failure, output contents are unspecified.
     * @note Input bounds are not modified or retained.
     * @note The returned view borrows output; it does not copy it.
     * @note No arbitrary tolerance may exclude an intersection.
     * @note Error construction may allocate and throw.
     */
    [[nodiscard]]
    Result<BoxSuccessorsView> map(
        BoxView reachable_box,
        std::span<AxisSuccessors> output) const;

private:
    const UniformGrid* grid_;
};

} // namespace symbolic