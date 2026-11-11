/**
 * @file command_witness.hpp
 * @brief Interface for extracting a controllable-predecessor witness.
 */

#pragma once

#include <concepts>
#include <cstdint>
#include <optional>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/state_set.hpp>

namespace symbolic {

/**
 * @brief A command witnessing predecessor membership, when one exists.
 *
 * An empty optional means that no command satisfies the required
 * successor-containment condition.
 *
 * Computation failures are represented separately by Result.
 */
using CommandWitness = std::optional<CommandId>;

/**
 * @brief Requirements for finding a command leading entirely into a set.
 *
 * Required associated types:
 * - Set: a type satisfying StateSet.
 * - Workspace: move-constructible reusable temporary storage.
 *
 * For state xi and target set A, find() returns a command sigma
 * satisfying:
 *
 *     g(xi, sigma) is nonempty
 *     and every successor belongs to A.
 *
 * Successful outcomes:
 * - An engaged CommandWitness contains a valid satisfying command.
 * - An empty CommandWitness certifies that no command satisfies
 *   the condition for the provider's fixed symbolic relation.
 *
 * Unknown transitions, exhausted resources, and numerical failures
 * must return Error. They must not produce an empty witness.
 *
 * Selection contract:
 * - Any satisfying command may be selected.
 * - The selection rule is deterministic for a fixed configuration,
 *   state, and target membership.
 * - No cost optimality is implied.
 * - Proving that no command exists need not enumerate commands if
 *   the backend can establish the result symbolically.
 *
 * Compatibility:
 * - target must be compatible with the provider.
 * - State and command encodings must match the transition relation.
 * - When used with a predecessor provider, both providers must
 *   describe the same relation and command interpretation.
 * - Equal counts alone do not establish semantic compatibility.
 *
 * Workspace:
 * - make_workspace() may allocate.
 * - Workspace is compatible with the provider that created it.
 * - Each concurrent query requires independent workspace.
 * - Workspace contents are unspecified after failure.
 *
 * Expected errors:
 * - ErrorCode::invalid_identifier for state identifiers exceeding
 *   ordinary_state_count().
 * - ErrorCode::incompatible_configuration for incompatible target
 *   sets or workspace.
 * - ErrorCode::resource_exhausted for insufficient resources.
 * - ErrorCode::backend_failure for backend failures.
 *
 * Errors from transition computations are propagated.
 *
 * @note State zero is a valid query. Under absorbing outside-state
 *       semantics, a witness exists exactly when zero belongs to
 *       target and at least one command is available.
 * @note Querying a target state does not automatically terminate:
 *       this operation checks transitions, not objective completion.
 * @note No target or workspace views are retained after find().
 * @note Cached containment answers must account for changes in
 *       target membership.
 * @note This is a scalar extraction interface. Symbolic backends
 *       may additionally provide bulk policy extraction.
 * @note Error construction may allocate and throw.
 */
template<class Provider>
concept CommandWitnessProvider =
    requires {
        typename Provider::Set;
        typename Provider::Workspace;

        requires StateSet<typename Provider::Set>;
        requires std::move_constructible<typename Provider::Workspace>;
    }
    && requires(
        const Provider& provider,
        StateId state,
        const typename Provider::Set& target,
        typename Provider::Workspace& workspace)
{
    { provider.ordinary_state_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { provider.command_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { provider.compatible_with(target) }
        noexcept -> std::same_as<bool>;

    { provider.make_workspace() }
        -> std::same_as<Result<typename Provider::Workspace>>;

    { provider.find(state, target, workspace) }
        -> std::same_as<Result<CommandWitness>>;
};

} // namespace symbolic