/**
 * @file predecessor.hpp
 * @brief Representation-independent controllable predecessor interface.
 */

#pragma once

#include <concepts>
#include <cstdint>

#include <symbolic/core/result.hpp>
#include <symbolic/sets/state_set.hpp>

namespace symbolic {

/**
 * @brief Requirements for exact controllable predecessor computation.
 *
 * A provider binds:
 * - A fixed symbolic transition relation.
 * - A command interpretation.
 * - A compatible state-set representation and universe.
 *
 * Required associated types:
 * - Set: a type satisfying StateSet.
 * - Workspace: move-constructible reusable temporary storage.
 *
 * Required operations:
 * - ordinary_state_count(): maximum ordinary state identifier.
 * - command_count(): number of commands, numbered from one.
 * - compatible_with(set): whether the set can be used directly.
 * - make_empty_set(): creates an empty compatible set.
 * - make_workspace(): creates compatible temporary storage.
 * - compute(): computes the restricted controllable predecessor.
 *
 * Mathematical contract:
 *
 * Given target set A and candidate set C, compute() returns:
 *
 *     output = C intersection Pre(A)
 *
 * where:
 *
 *     Pre(A) = {
 *         state :
 *         there exists a command such that
 *         g(state, command) is nonempty and
 *         every successor belongs to A
 *     }.
 *
 * Candidate membership restricts predecessor states only.
 * It does not restrict which successors must be checked.
 *
 * Successor nonemptiness must be established explicitly or follow
 * from a validated transition-provider invariant. An empty successor
 * set must not make a command winning by vacuous truth.
 *
 * Exactness:
 * - A successful computation returns the complete restricted
 *   predecessor for the provider's fixed symbolic relation.
 * - Unknown or uncomputed transitions must not be interpreted as
 *   empty transitions or losing commands.
 * - Incomplete computation must return an error.
 * - Sound under-approximations require a separate interface.
 *
 * The symbolic relation may conservatively approximate concrete
 * dynamics. Exact predecessor computation refers to that chosen
 * relation, not to the concrete system.
 *
 * Universe compatibility:
 * - Target, candidates, and output must all be compatible with
 *   the provider and with each other.
 * - Equal state counts alone do not establish compatibility.
 * - The provider's transition interpretation must match the sets'
 *   interpretation of state identifiers.
 *
 * Outside-state semantics:
 * - Identifier zero is part of the universe.
 * - For the absorbing relation g(0, command) = {0}, zero belongs
 *   to the result exactly when it belongs to both target and
 *   candidates, assuming at least one available command.
 * - Safety or admissibility restrictions are supplied through
 *   sets; this operation does not silently remove zero.
 *
 * Output contract:
 * - output must be a distinct object from target and candidates.
 * - target and candidates may be the same object.
 * - Distinct objects may share backend storage if value semantics
 *   preserve the input sets during output mutation.
 * - On success, output is completely replaced by the result.
 * - On failure, output remains usable in the same universe/context,
 *   but its membership is unspecified.
 *
 * Workspace contract:
 * - make_workspace() may allocate.
 * - Workspace is compatible with the provider that created it.
 * - Compatibility with other instances is not assumed.
 * - Each concurrent computation uses independent workspace.
 * - Workspace contents are unspecified after failure.
 *
 * Expected errors include:
 * - ErrorCode::incompatible_configuration for incompatible sets
 *   or workspace.
 * - ErrorCode::invalid_argument for prohibited output aliasing.
 * - ErrorCode::resource_exhausted for insufficient resources.
 * - ErrorCode::backend_failure for backend failures.
 *
 * Errors from underlying transition computations are propagated.
 *
 * @note No state enumeration or transition-storage format is required.
 *       Explicit, on-demand, and decision-diagram backends may use
 *       different algorithms to implement the same operation.
 * @note Successful computation may allocate; concrete backends may
 *       provide stronger guarantees.
 * @note Relation configuration must remain fixed throughout synthesis.
 * @note Cached answers depending on target or candidate membership
 *       must be invalidated when those sets change.
 * @note No controller or command witness is produced by this interface.
 * @note Error construction may allocate and throw.
 */
template<class Provider>
concept PredecessorProvider =
    requires {
        typename Provider::Set;
        typename Provider::Workspace;

        requires StateSet<typename Provider::Set>;
        requires std::move_constructible<typename Provider::Workspace>;
    }
    && requires(
        const Provider& provider,
        const typename Provider::Set& target,
        const typename Provider::Set& candidates,
        typename Provider::Set& output,
        typename Provider::Workspace& workspace)
{
    { provider.ordinary_state_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { provider.command_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { provider.compatible_with(target) }
        noexcept -> std::same_as<bool>;

    { provider.make_empty_set() }
        -> std::same_as<Result<typename Provider::Set>>;

    { provider.make_workspace() }
        -> std::same_as<Result<typename Provider::Workspace>>;

    { provider.compute(
        target,
        candidates,
        output,
        workspace) }
        -> std::same_as<Result<void>>;
};

} // namespace symbolic