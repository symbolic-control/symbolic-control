/**
 * @file policy_builder.hpp
 * @brief Interface for constructing immutable state-feedback policies.
 */

#pragma once

#include <concepts>
#include <cstdint>
#include <utility>

#include <symbolic/controllers/policy.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/state_set.hpp>

namespace symbolic {

/**
 * @brief Requirements for constructing a deterministic policy.
 *
 * Required associated types:
 * - Set: a type satisfying StateSet.
 * - Policy: a type satisfying StateFeedbackPolicy, using the same Set.
 *
 * A newly created builder has:
 * - A fixed state universe and command interpretation.
 * - A positive command count.
 * - No recorded decisions.
 *
 * Each ordinary state is initially unrecorded and may receive
 * exactly one decision:
 * - Apply a valid command.
 * - Terminate because the objective is complete.
 *
 * outside_state must never receive a decision.
 *
 * Required queries:
 * - ordinary_state_count(): maximum ordinary state identifier.
 * - command_count(): number of admissible commands.
 * - compatible_with(set): compatibility with the builder's universe.
 * - recorded_domain(): immutable view of states with decisions.
 *
 * Command recording:
 * - record_command(state, command) records one command.
 * - State must be in [1, ordinary_state_count()].
 * - Command must be in [1, command_count()].
 * - State must not already have a decision.
 * - Repeating even an identical decision is rejected.
 *
 * Terminal recording:
 * - mark_terminal(states) marks every supplied state as terminal.
 * - The supplied set must be compatible.
 * - It must exclude outside_state.
 * - It must be disjoint from recorded_domain().
 * - An empty compatible set is a successful no-op.
 *
 * Successful recording adds exactly the requested states to the
 * recorded domain and preserves all existing decisions.
 *
 * Failure behavior:
 * - Validation failures leave the builder unchanged.
 * - If a backend failure prevents transactional recording, the
 *   implementation must either leave the builder unchanged or
 *   mark it unusable for further recording and finalization.
 * - A failed operation must never allow a partial policy to be
 *   finalized silently.
 *
 * Finalization:
 *
 *     std::move(builder).finish(expected_domain)
 *
 * - expected_domain must be compatible and exclude outside_state.
 * - recorded_domain() must equal expected_domain exactly.
 * - Every expected state must have exactly one valid decision.
 * - Success returns an immutable policy preserving those decisions.
 * - The policy's winning domain equals expected_domain.
 * - State and command interpretations are preserved.
 * - No reference to expected_domain is retained.
 * - After finish() is invoked, the builder must not be used again,
 *   regardless of success or failure; it may only be destroyed.
 *
 * The resulting policy must not depend on the builder's lifetime.
 * Backend contexts may be shared or borrowed under separately
 * documented lifetime requirements.
 *
 * Mathematical obligations:
 * - Safety synthesis records only commands preserving its winning
 *   domain and marks no terminal states.
 * - Reachability synthesis marks the admissible target as terminal
 *   and records commands certified to make progress.
 * - Rejecting overwrites preserves earlier decisions, but does not
 *   itself establish their correctness or progress.
 * - Structural completeness does not prove controller correctness.
 *
 * Expected errors:
 * - ErrorCode::invalid_identifier for out-of-range identifiers.
 * - ErrorCode::invalid_argument for state zero, duplicate decisions,
 *   overlapping terminal insertion, or incomplete finalization.
 * - ErrorCode::incompatible_configuration for incompatible sets.
 * - ErrorCode::resource_exhausted for insufficient resources.
 * - ErrorCode::backend_failure for backend failures.
 *
 * @note recorded_domain() is borrowed and must not be used as a
 *       concurrently changing input. Its membership changes as
 *       decisions are recorded.
 * @note References to the recorded domain must not be used after
 *       moving, destroying, or consuming the builder.
 * @note Recording is not required to be thread-safe.
 * @note Allocation guarantees are implementation-specific.
 * @note This interface supports scalar command extraction. Bulk
 *       symbolic policy construction may expose additional operations.
 * @note Error construction and backend operations may throw under
 *       their documented guarantees.
 */
template<class Builder>
concept PolicyBuilder =
    requires {
        typename Builder::Set;
        typename Builder::Policy;

        requires StateSet<typename Builder::Set>;
        requires StateFeedbackPolicy<typename Builder::Policy>;

        requires std::same_as<
            typename Builder::Set,
            typename Builder::Policy::Set>;
    }
    && requires(
        const Builder& read_only,
        Builder& builder,
        StateId state,
        CommandId command,
        const typename Builder::Set& states)
{
    { read_only.ordinary_state_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { read_only.command_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { read_only.compatible_with(states) }
        noexcept -> std::same_as<bool>;

    { read_only.recorded_domain() }
        noexcept -> std::same_as<const typename Builder::Set&>;

    { builder.record_command(state, command) }
        -> std::same_as<Result<void>>;

    { builder.mark_terminal(states) }
        -> std::same_as<Result<void>>;

    { std::move(builder).finish(states) }
        -> std::same_as<Result<typename Builder::Policy>>;
};

} // namespace symbolic