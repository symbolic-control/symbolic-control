/**
 * @file successor_provider.hpp
 * @brief Representation-independent traversal of symbolic successors.
 */

#pragma once

#include <concepts>
#include <cstdint>
#include <optional>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>

namespace symbolic {

/**
 * @brief Requirements for traversing a fixed symbolic transition relation.
 *
 * Required associated type:
 * - Workspace: move-constructible query and traversal storage.
 *
 * Required operations:
 * - ordinary_state_count(): maximum ordinary state identifier.
 * - command_count(): number of commands, numbered from one.
 * - make_workspace(): creates compatible traversal storage.
 * - start(state, command, workspace): initializes a query.
 * - next(workspace): produces a successor or signals exhaustion.
 *
 * Identifier conventions:
 * - States range from zero through ordinary_state_count().
 * - State zero denotes outside_state.
 * - Commands range from one through command_count().
 * - State zero is absorbing for every valid command.
 *
 * Relation contract:
 * - Each valid state-command pair defines a fixed successor set.
 * - Successful traversal yields every member exactly once.
 * - Every returned identifier belongs to the provider's universe.
 * - Traversal order is deterministic for a fixed configuration.
 * - Identifiers need not be yielded in increasing order.
 * - Workspace history must not change transition membership.
 *
 * The relation may conservatively approximate concrete dynamics.
 * Traversal is complete with respect to that selected relation.
 *
 * Empty transitions:
 * - Ordinary-state transitions may be empty.
 * - Successful immediate exhaustion represents an empty transition.
 * - An empty transition must not satisfy controllable-predecessor
 *   membership by vacuous truth.
 * - Unknown or failed computations must never appear as empty sets.
 *
 * Cursor protocol:
 * 1. Obtain workspace through make_workspace().
 * 2. Call start() with valid state and command identifiers.
 * 3. Repeatedly call next() until exhaustion or an error.
 *
 * start():
 * - Validates identifiers and workspace compatibility.
 * - Replaces any previous query, including a partially traversed one.
 * - On success, initializes a valid cursor.
 * - On failure, invalidates that workspace's cursor.
 * - May defer computation until next(); success does not guarantee
 *   that all subsequent calls will succeed.
 *
 * next():
 * - An engaged optional contains the next StateId.
 * - An empty optional means successful exhaustion.
 * - Error means computation failure, not exhaustion.
 * - Repeated calls after exhaustion return an empty optional.
 * - Calling before successful start(), or after a query error,
 *   produces ErrorCode::invalid_argument for compatible workspace.
 * - Any query error invalidates the cursor until a new start().
 *
 * Early termination:
 * - A consumer may stop after finding a counterexample.
 * - Early termination cannot establish a property requiring all
 *   successors to be checked.
 * - No explicit close operation is required.
 * - start() resets the traversal for the next query.
 *
 * Workspace and ownership:
 * - make_workspace() may allocate.
 * - Workspace is compatible with the provider that created it.
 * - Compatibility with other instances is not assumed.
 * - Provider and borrowed dependencies remain valid and unchanged
 *   while their workspaces are used.
 * - Do not move the provider while a workspace is in use.
 * - Each concurrent traversal requires independent workspace.
 * - Workspace contents are unspecified after failure.
 *
 * Expected errors:
 * - ErrorCode::invalid_identifier for invalid state or command IDs.
 * - ErrorCode::incompatible_configuration for workspace mismatches.
 * - ErrorCode::invalid_argument for invalid cursor usage.
 * - ErrorCode::resource_exhausted for insufficient resources.
 * - ErrorCode::numerical_failure for uncertifiable computations.
 * - ErrorCode::backend_failure for backend failures.
 *
 * Underlying computation errors are propagated with relevant context.
 *
 * @note This interface does not impose a concrete successor-storage
 *       format or require materializing a list of identifiers.
 * @note Providers may expose additional operations for compact-range
 *       traversal or bulk containment checks.
 * @note No allocation guarantee is imposed on start() or next();
 *       concrete providers document stronger guarantees where supported.
 * @note State numbering must match the consumer's state-set universe.
 *       Equal counts alone do not establish semantic compatibility.
 * @note BDD-based predecessor implementations may operate directly on
 *       relations without implementing this enumeration interface.
 * @note Error construction may allocate and throw.
 */
template<class Provider>
concept SuccessorProvider =
    requires {
        typename Provider::Workspace;

        requires std::move_constructible<typename Provider::Workspace>;
    }
    && requires(
        const Provider& provider,
        StateId state,
        CommandId command,
        typename Provider::Workspace& workspace)
{
    { provider.ordinary_state_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { provider.command_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { provider.make_workspace() }
        -> std::same_as<Result<typename Provider::Workspace>>;

    { provider.start(state, command, workspace) }
        -> std::same_as<Result<void>>;

    { provider.next(workspace) }
        -> std::same_as<Result<std::optional<StateId>>>;
};

/** @brief Inclusive interval of consecutive symbolic state identifiers. */
struct SuccessorRange {
    StateId first;
    StateId last;
};

/**
 * @brief Optional cursor operation for consuming consecutive successors.
 *
 * next_range() follows the same cursor and error protocol as next().
 * Expanding each range in increasing order yields the same sequence as
 * individual traversal. Ranges may be singletons, including {0, 0}, and
 * can be interleaved with calls to next() after the same start().
 */
template<class Provider>
concept RangeSuccessorProvider =
    SuccessorProvider<Provider> &&
    requires(const Provider& provider, typename Provider::Workspace& workspace) {
        { provider.next_range(workspace) }
            -> std::same_as<Result<std::optional<SuccessorRange>>>;
    };

/**
 * @brief Optional exact query for containment in all ordinary states.
 *
 * True iff the successor set is nonempty and every successor is in [1, m].
 * The provider validates its result and propagates computation errors. A
 * bulk query may replace an active traversal in the supplied workspace.
 */
template<class Provider>
concept OrdinaryGridSubsetProvider = SuccessorProvider<Provider> &&
    requires(const Provider& provider, typename Provider::Workspace& workspace,
             StateId state, CommandId command) {
        { provider.nonempty_within_ordinary_grid(state, command, workspace) }
            -> std::same_as<Result<bool>>;
    };

} // namespace symbolic
