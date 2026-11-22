/**
 * @file on_demand.hpp
 * @brief On-demand computation of compact symbolic successors.
 */

#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

#include <symbolic/abstraction/box_successors.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/discretization/box.hpp>
#include <symbolic/discretization/command_set.hpp>
#include <symbolic/discretization/uniform_grid.hpp>
#include <symbolic/reachability/enclosure.hpp>

namespace symbolic {

/** @brief Slot capacity and query counts for one transition workspace. */
struct TransitionCacheStatistics {
    std::size_t slots;
    std::uint64_t hits;
    std::uint64_t misses;
};

/**
 * @brief Computes transitions without storing the full relation.
 *
 * @tparam EnclosureProvider Certified one-step box-enclosure provider.
 *
 * Ordinary-state computation:
 * - Reconstruct conservative closed-cell bounds.
 * - Decode the selected concrete command.
 * - Enclose the one-step reachable set.
 * - Map the enclosure to compact symbolic successors.
 *
 * The outside state is absorbing:
 *
 *     g(outside_state, command) = {outside_state}.
 *
 * @note Borrows the grid, command set, and enclosure provider.
 *       These dependencies must outlive this object and its
 *       workspaces and must not be moved or reconfigured while used.
 * @note Owns a copy of the disturbance-box bounds.
 * @note Can cache certified physical successors in each workspace.
 *       Results do not depend on the synthesis target or automaton state.
 * @note A fixed configuration must define a stable transition
 *       relation throughout synthesis. Scheduling and workspace
 *       reuse must not change the returned successor set.
 */
template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
class OnDemandTransitions {
public:
    /**
     * @brief Reusable storage for a transition query.
     *
     * Compatible with providers borrowing the same grid, command
     * set, and enclosure-provider instances.
     *
     * @note Each concurrent query requires a separate workspace.
     * @note Returned successor views borrow this workspace.
     * @note Retains the last certified cell bounds for the current rounding
     *       configuration and the last decoded command.
     */
    class Workspace {
    public:
        Workspace(const Workspace&) = delete;
        Workspace& operator=(const Workspace&) = delete;

        Workspace(Workspace&&) = default;
        Workspace& operator=(Workspace&&) = delete;

        /** @brief Counts successful lookups and misses since workspace creation. */
        [[nodiscard]]
        TransitionCacheStatistics cache_statistics() const noexcept {
            return {cache_entries_.size(), cache_hits_, cache_misses_};
        }

    private:
        friend class OnDemandTransitions;

        /**
         * @brief Initializes dependency identities and nested workspace.
         *
         * make_workspace() allocates the remaining buffers.
         */
        Workspace(
            const UniformGrid* grid,
            const CartesianCommandSet* commands,
            const EnclosureProvider* enclosure,
            typename EnclosureProvider::Workspace enclosure_workspace);

        const UniformGrid* grid_;
        const CartesianCommandSet* commands_;
        const EnclosureProvider* enclosure_;

        typename EnclosureProvider::Workspace enclosure_workspace_;

        std::vector<Real> cell_lower_;
        std::vector<Real> cell_upper_;
        std::vector<Real> command_;

        StateId cached_cell_{0};
        CommandId cached_command_{0};
        std::pair<int, unsigned> cached_cell_rounding_{};

        std::vector<Real> reachable_lower_;
        std::vector<Real> reachable_upper_;

        std::vector<AxisSuccessors> successor_axes_;

        struct CacheEntry {
            StateId state{0};
            CommandId command{0};
            bool includes_outside = false;
        };
        std::shared_ptr<const std::size_t> cache_configuration_;
        std::vector<CacheEntry> cache_entries_;
        std::vector<AxisSuccessors> cache_axes_;
        std::pair<int, unsigned> cache_rounding_{};
        std::uint64_t cache_hits_ = 0;
        std::uint64_t cache_misses_ = 0;
    };

    /**
     * @brief Validates configuration and copies disturbance bounds.
     *
     * Reference wrappers make borrowing explicit and prevent direct
     * binding to temporary dependencies.
     *
     * Validation requires:
     * - grid.dimension() == enclosure.state_dimension().
     * - commands.dimension() == enclosure.command_dimension().
     * - Both disturbance vectors match disturbance_dimension().
     * - Disturbance bounds are finite and componentwise ordered.
     *
     * Reported errors include:
     * - ErrorCode::dimension_mismatch for inconsistent dimensions.
     * - ErrorCode::invalid_argument for nonfinite bounds.
     * - ErrorCode::invalid_bounds for reversed bounds.
     * - ErrorCode::resource_exhausted for allocation failures or
     *   container capacity limits.
     *
     * @pre Dependencies have not been moved from.
     * @pre The enclosure method and model support every command
     *      and every closed-cell enclosure that will be queried,
     *      together with the supplied disturbance box.
     *
     * @note Domain and mathematical-assumption validity are user
     *       obligations; matching dimensions does not establish them.
     * @note Input disturbance storage is borrowed only during creation.
     * @note Error construction may itself allocate and throw.
     */
    [[nodiscard]]
    static Result<OnDemandTransitions> create(
        std::reference_wrapper<const UniformGrid> grid,
        std::reference_wrapper<const CartesianCommandSet> commands,
        std::reference_wrapper<const EnclosureProvider> enclosure,
        BoxView disturbance_box);

    /**
     * @brief Creates transitions with an optional cache in each workspace.
     * @param max_cache_bytes Limit on entry and axis payload per workspace.
     *
     * Zero disables caching. A budget smaller than a single entry creates
     * zero slots. The cache is direct-mapped and stores only successful
     * queries. It is scoped to this configuration and its copies. A workspace
     * from another compatible configuration is usable without its cache.
     */
    [[nodiscard]]
    static Result<OnDemandTransitions> create(
        std::reference_wrapper<const UniformGrid> grid,
        std::reference_wrapper<const CartesianCommandSet> commands,
        std::reference_wrapper<const EnclosureProvider> enclosure,
        BoxView disturbance_box,
        std::size_t max_cache_bytes);

    OnDemandTransitions(const OnDemandTransitions&) = default;
    OnDemandTransitions(OnDemandTransitions&&) noexcept = default;

    OnDemandTransitions& operator=(const OnDemandTransitions&) = delete;
    OnDemandTransitions& operator=(OnDemandTransitions&&) = delete;

    /** @brief Returns the number of ordinary states, excluding zero. */
    [[nodiscard]]
    std::uint64_t cell_count() const noexcept {
        return grid_->cell_count();
    }

    /** @brief Returns the number of admissible commands. */
    [[nodiscard]]
    std::uint64_t command_count() const noexcept {
        return commands_->command_count();
    }

    /** @brief Returns the borrowed grid. */
    [[nodiscard]]
    const UniformGrid& grid() const noexcept {
        return *grid_;
    }

    /**
     * @brief Creates storage for repeated transition queries.
     *
     * Allocates state-sized cell and reachable-box buffers,
     * a command-sized vector, per-axis successor storage,
     * the enclosure provider's workspace, and any configured cache.
     *
     * Dependency errors are propagated. Allocation failures are
     * reported as ErrorCode::resource_exhausted where possible.
     */
    [[nodiscard]]
    Result<Workspace> make_workspace() const;

    /**
     * @brief Computes the successors of one state-command pair.
     *
     * @param state State identifier in [0, cell_count()].
     * @param command Command identifier in [1, command_count()].
     * @param workspace Compatible reusable storage.
     * @return A borrowed compact successor view or an Error.
     *
     * Identifiers and workspace compatibility are validated first.
     *
     * For outside_state, returns only outside_state without calling
     * the enclosure provider. Every ordinary-axis range is empty.
     *
     * For ordinary states, performs cell-bound reconstruction,
     * command decoding, reachable enclosure, and successor mapping.
     *
     * On success:
     * - The successor set is nonempty.
     * - Every concrete successor is covered by the symbolic relation.
     * - No allocation occurs.
     *
     * Reported errors include:
     * - ErrorCode::invalid_identifier for invalid state or command IDs.
     * - ErrorCode::incompatible_configuration for incompatible
     *   or moved-from workspace storage.
     *
     * Errors from grid, command, enclosure, and mapping operations
     * are propagated.
     *
     * @note The returned view is valid only while its grid and
     *       workspace storage remain valid and unchanged.
     * @note Treat any subsequent query using this workspace as
     *       invalidating previously returned views, even on failure.
     * @note On failure, workspace contents are unspecified. Failure
     *       must never be interpreted as an empty successor set.
     * @note Concurrent calls require separate workspaces and an
     *       enclosure provider supporting concurrent const calls.
     */
    [[nodiscard]]
    Result<BoxSuccessorsView> successors(
        StateId state,
        CommandId command,
        Workspace& workspace) const;

private:
    OnDemandTransitions(
        const UniformGrid& grid,
        const CartesianCommandSet& commands,
        const EnclosureProvider& enclosure,
        std::vector<Real> disturbance_lower,
        std::vector<Real> disturbance_upper,
        std::shared_ptr<const std::size_t> cache_configuration);

    const UniformGrid* grid_;
    const CartesianCommandSet* commands_;
    const EnclosureProvider* enclosure_;

    std::vector<Real> disturbance_lower_;
    std::vector<Real> disturbance_upper_;
    // A shared identity distinguishes disturbance/configuration instances
    // even when they borrow identical dependencies.
    std::shared_ptr<const std::size_t> cache_configuration_;
};

} // namespace symbolic

#include <symbolic/transitions/on_demand.tpp>
