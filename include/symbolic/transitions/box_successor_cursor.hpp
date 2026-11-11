/**
 * @file box_successor_cursor.hpp
 * @brief Cursor adapter for compact box-shaped symbolic successors.
 */

#pragma once

#include <concepts>
#include <cstdint>
#include <optional>
#include <vector>

#include <symbolic/abstraction/box_successors.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/discretization/uniform_grid.hpp>
#include <symbolic/reachability/enclosure.hpp>
#include <symbolic/transitions/on_demand.hpp>
#include <symbolic/transitions/successor_provider.hpp>

namespace symbolic {

/**
 * @brief Traverses compact physical successors one identifier at a time.
 *
 * Adapts OnDemandTransitions to the SuccessorProvider interface.
 *
 * Traversal order:
 * - outside_state first, when present.
 * - Ordinary successors in increasing StateId order.
 *
 * Ordinary traversal uses the Cartesian product of the per-axis
 * intervals. The first coordinate varies fastest, matching UniformGrid.
 *
 * @note Borrows the transition provider, which must outlive this
 *       adapter and its workspaces and remain unchanged while used.
 * @note Does not change the underlying transition relation.
 * @note Does not materialize a list of successor identifiers.
 * @note Does not perform target-set membership checks.
 */
template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
class BoxSuccessorCursor {
public:
    using Transitions = OnDemandTransitions<EnclosureProvider>;

    /**
     * @brief Reusable storage and state for one traversal.
     *
     * Contains the underlying transition workspace, an owned copy
     * of the compact axis ranges, and current traversal coordinates.
     *
     * @note Compatible only with the adapter instance that created it.
     * @note Each concurrent traversal requires separate workspace.
     * @note Do not move the adapter while its workspace is in use.
     * @note Moved-from workspaces may only be destroyed.
     */
    class Workspace {
    public:
        Workspace(const Workspace&) = delete;
        Workspace& operator=(const Workspace&) = delete;

        Workspace(Workspace&&) = default;
        Workspace& operator=(Workspace&&) = delete;

    private:
        friend class BoxSuccessorCursor;

        /**
         * @brief Initializes ownership identity and nested workspace.
         *
         * make_workspace() allocates the remaining traversal buffers.
         */
        Workspace(
            const BoxSuccessorCursor* owner,
            typename Transitions::Workspace transition_workspace);

        const BoxSuccessorCursor* owner_;
        typename Transitions::Workspace transition_workspace_;

        // Owned ranges avoid retaining a view into nested workspace.
        std::vector<AxisSuccessors> axes_;

        // Coordinates of the next ordinary successor to yield.
        std::vector<CellIndex> coordinates_;

        // Active interval within each axis: zero or one.
        std::vector<std::uint8_t> interval_indices_;

        bool query_valid_ = false;
        bool outside_pending_ = false;
        bool ordinary_pending_ = false;
    };

    /**
     * @brief Binds an existing transition provider.
     *
     * @pre transitions has not been moved from.
     *
     * @note Does not allocate.
     */
    explicit BoxSuccessorCursor(
        const Transitions& transitions) noexcept
        : transitions_(&transitions) {}

    /// @brief Prevents borrowing a temporary provider.
    BoxSuccessorCursor(Transitions&&) = delete;

    /// @brief Prevents borrowing a const temporary provider.
    BoxSuccessorCursor(const Transitions&&) = delete;

    BoxSuccessorCursor(const BoxSuccessorCursor&) = default;
    BoxSuccessorCursor(BoxSuccessorCursor&&) noexcept = default;

    BoxSuccessorCursor& operator=(const BoxSuccessorCursor&) = delete;
    BoxSuccessorCursor& operator=(BoxSuccessorCursor&&) = delete;

    /** @brief Returns the maximum ordinary physical state identifier. */
    [[nodiscard]]
    std::uint64_t ordinary_state_count() const noexcept {
        return transitions_->cell_count();
    }

    /** @brief Returns the number of admissible commands. */
    [[nodiscard]]
    std::uint64_t command_count() const noexcept {
        return transitions_->command_count();
    }

    /**
     * @brief Exposes the underlying compact transition provider.
     *
     * Allows specialized consumers to use compact successor queries
     * rather than individual identifier traversal.
     *
     * @note The returned reference is borrowed.
     */
    [[nodiscard]]
    const Transitions& underlying() const noexcept {
        return *transitions_;
    }

    /**
     * @brief Creates storage for repeated transition traversals.
     *
     * Creates the nested transition workspace and allocates:
     * - One AxisSuccessors entry per dimension.
     * - One CellIndex per dimension.
     * - One interval-selection index per dimension.
     *
     * @return Compatible workspace or an Error.
     *
     * Dependency errors are propagated. Allocation failures and
     * capacity limits produce ErrorCode::resource_exhausted where
     * possible.
     *
     * @note Adapter storage is O(grid dimension).
     * @note Error construction may allocate and throw.
     */
    [[nodiscard]]
    Result<Workspace> make_workspace() const;

    /**
     * @brief Initializes traversal for one state-command pair.
     *
     * @param state Identifier in [0, ordinary_state_count()].
     * @param command Identifier in [1, command_count()].
     * @param workspace Workspace created by this adapter.
     * @return Success or an Error.
     *
     * Operation:
     * - Validate workspace compatibility and identifiers.
     * - Invalidate any previous query in this workspace.
     * - Obtain compact successors from the underlying provider.
     * - Validate and copy their axis ranges into owned storage.
     * - Initialize coordinates to the first active interval endpoints.
     * - Record whether outside_state must be yielded.
     * - Mark the new cursor valid.
     *
     * Compact-result validation checks:
     * - The view refers to the underlying provider's grid.
     * - Axis count matches grid dimension.
     * - Every interval count is at most two.
     * - Active intervals are in range, ordered, disjoint, and
     *   nonadjacent as required by AxisSuccessors.
     * - The complete successor set is nonempty, as required by
     *   OnDemandTransitions.
     *
     * If any axis has no ordinary coordinates, there are no ordinary
     * successors. outside_state may still be present.
     *
     * Reports:
     * - ErrorCode::invalid_identifier for invalid identifiers.
     * - ErrorCode::incompatible_configuration for incompatible
     *   or moved-from workspace storage.
     * - ErrorCode::internal_invariant_violation for malformed
     *   successful transition results.
     *
     * Underlying computation errors are propagated.
     *
     * @note A new start() may replace a partially traversed query.
     * @note On failure with compatible workspace, its cursor is invalid.
     * @note An incompatible workspace is not modified.
     * @note Does not allocate on success.
     */
    [[nodiscard]]
    Result<void> start(
        StateId state,
        CommandId command,
        Workspace& workspace) const;

    /**
     * @brief Returns the next successor or successful exhaustion.
     *
     * @return An engaged optional containing a successor, an empty
     *         optional after exhaustion, or an Error.
     *
     * If outside_state is pending, yield it first.
     *
     * Otherwise, encode the current ordinary coordinates and advance
     * the cursor with the first coordinate varying fastest:
     * - Advance within the current interval.
     * - Then advance to the next interval on that axis, if present.
     * - Otherwise reset that axis and carry to the next axis.
     *
     * After the final combination, ordinary traversal is exhausted.
     *
     * The implementation must avoid overflow when advancing coordinates,
     * encoding identifiers, and checking interval adjacency.
     *
     * Reports:
     * - ErrorCode::incompatible_configuration for incompatible workspace.
     * - ErrorCode::invalid_argument when no valid query is active.
     * - ErrorCode::internal_invariant_violation for invalid cursor data.
     *
     * @note Each successor is yielded exactly once.
     * @note Repeated calls after exhaustion return an empty optional.
     * @note Errors invalidate a compatible cursor until start() succeeds.
     * @note Does not allocate on success.
     * @note No total Cartesian-product size need be computed.
     * @note Error construction may allocate and throw.
     */
    [[nodiscard]]
    Result<std::optional<StateId>> next(
        Workspace& workspace) const;

private:
    const Transitions* transitions_;
};

} // namespace symbolic