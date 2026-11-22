/**
 * @file reachability_controller.hpp
 * @brief Synthesis of a terminating reachability controller.
 */

#pragma once

#include <concepts>
#include <cstddef>

#include <symbolic/controllers/policy_builder.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/packed_state_set.hpp>
#include <symbolic/synthesis/command_witness.hpp>
#include <symbolic/synthesis/predecessor.hpp>
#include <symbolic/synthesis/reachability_set_updates.hpp>
#include <symbolic/synthesis/worklist_options.hpp>
#include <symbolic/transitions/successor_provider.hpp>

namespace symbolic {

/**
 * @brief Synthesizes a controller for maximal symbolic reachability.
 *
 * @tparam Provider Implements predecessor computation and command
 *                  witness extraction for the same fixed relation.
 * @tparam Builder Constructs the resulting immutable policy.
 *
 * @param provider Fixed symbolic predecessor and witness provider.
 * @param target Symbolic target specification T.
 * @param admissible States D permitted before and at target arrival.
 * @param builder Empty policy builder, consumed by this operation.
 * @return A completed reachability policy, or an Error.
 *
 * Initialization:
 *
 *     R_0 = T intersection D.
 *
 * Mark every state in R_0 as terminal.
 * No command is required at these states.
 *
 * Iteration:
 *
 *     L_(k+1) = (D intersection Pre(R_k)) minus R_k
 *     R_(k+1) = R_k union L_(k+1).
 *
 * For every state xi in L_(k+1), obtain and record a command sigma
 * satisfying:
 *
 *     g(xi, sigma) is nonempty
 *     and g(xi, sigma) is a subset of R_k.
 *
 * All witnesses for a layer must use the same unchanged R_k.
 * Only after recording the layer's commands is R_(k+1) adopted.
 * Previously recorded decisions must not be overwritten.
 *
 * Stop when the new layer is empty and finalize the builder
 * against the completed winning domain.
 *
 * Progress guarantee:
 * - A state's conceptual rank is the iteration at which it first
 *   enters the winning domain.
 * - Terminal states have rank zero.
 * - Every selected-command successor from a nonterminal winning
 *   state has strictly smaller rank.
 * - Consequently, every controlled symbolic trajectory reaches
 *   the target in finitely many steps while remaining in D.
 *
 * Explicit rank storage is not required by this interface.
 * The construction order establishes the progress argument.
 *
 * Successful policy behavior:
 * - winning_domain() is the completed least fixed point.
 * - States in T intersection D return TargetReached.
 * - Other winning states return ApplyCommand.
 * - Valid states outside the winning domain return
 *   OutsideWinningDomain.
 *
 * Target arrival terminates the objective. No post-arrival
 * invariance or safety guarantee is implied.
 *
 * Validation before synthesis:
 * - target and admissible are compatible with each other,
 *   provider, and builder.
 * - State counts agree.
 * - Provider and builder command counts agree and are positive.
 * - admissible excludes outside_state.
 * - builder.recorded_domain() is empty.
 *
 * Target states outside admissible are ignored through intersection.
 *
 * Mathematical obligations:
 * - provider.compute() and provider.find() use the same fixed
 *   transition relation and command interpretation.
 * - The symbolic target and admissible sets soundly represent
 *   their concrete specifications.
 * - The builder uses the provider's state and command encodings.
 *
 * Matching dimensions and counts alone cannot establish these
 * semantic obligations.
 *
 * Failure behavior:
 * - Propagate predecessor, set-operation, witness, and builder errors.
 * - An empty witness for a state in a newly computed winning layer
 *   produces ErrorCode::internal_invariant_violation.
 * - Never substitute a command that merely stays inside the final
 *   winning domain; that does not establish progress.
 * - Never return a partially constructed policy after failure.
 *
 * Expected validation errors:
 * - ErrorCode::incompatible_configuration for incompatible sets,
 *   state counts, or command counts.
 * - ErrorCode::invalid_argument for outside_state in admissible,
 *   a nonempty builder, or zero available commands.
 *
 * Resource and ownership contract:
 * - provider, target, and admissible are borrowed for this call.
 * - Their configuration and membership remain unchanged.
 * - builder is owned and consumed even on failure.
 * - Working sets and provider workspace may allocate.
 * - Working buffers and witness workspace are reused.
 * - Intermediate winning sets need not all be retained.
 * - No full transition relation needs to be materialized.
 *
 * The returned policy must not borrow temporary synthesis storage.
 * External backend-context lifetime requirements remain those
 * documented by the concrete policy implementation.
 *
 * @note An empty admissible target yields a valid empty policy.
 * @note Maximality refers to the winning domain for the selected
 *       symbolic relation, not to the concrete system.
 * @note One valid command is selected per nonterminal winning state.
 *       General cost optimization is outside this interface.
 * @note Errors should retain the operation and relevant state
 *       identifier when witness extraction or recording fails.
 * @note Error construction and dependency operations may throw
 *       according to their documented contracts.
 */
template<class Provider, class Builder>
    requires PredecessorProvider<Provider>
          && CommandWitnessProvider<Provider>
          && PolicyBuilder<Builder>
          && std::move_constructible<Builder>
          && std::same_as<
                 typename Provider::Set,
                 typename Builder::Set>
[[nodiscard]]
Result<typename Builder::Policy> synthesize_reachability_controller(
    const Provider& provider,
    const typename Provider::Set& target,
    const typename Provider::Set& admissible,
    Builder builder);

/**
 * @brief Selects generic or fused packed updates for on-demand reachability.
 *
 * The fused strategy keeps a remaining candidate set and consumes each
 * new layer in a single word pass. It requires PackedStateSet.
 */
template<class Provider, class Builder>
    requires PredecessorProvider<Provider>
          && CommandWitnessProvider<Provider>
          && PolicyBuilder<Builder>
          && std::move_constructible<Builder>
          && std::same_as<
                 typename Provider::Set,
                 typename Builder::Set>
[[nodiscard]]
Result<typename Builder::Policy> synthesize_reachability_controller(
    const Provider& provider,
    const typename Provider::Set& target,
    const typename Provider::Set& admissible,
    Builder builder,
    ReachabilitySetUpdates updates);

/**
 * @brief Synthesizes reachability using a reverse transition index.
 * @param max_worklist_bytes Peak allocation bytes for the index, its build
 *        buffers, and the worklist. Set, provider, and policy allocations
 *        are separate.
 *
 * Uses the same winning layers and lowest-ID command per layer as the
 * explicit on-demand solver. Zero budget or an index that cannot fit the
 * budget or compact identifiers selects on-demand synthesis before any
 * decisions are recorded. Provider and allocation failures are errors.
 * Only outgoing transitions of admissible nonterminal states are queried
 * by the index builder.
 *
 * @pre The state and command encodings match those of transitions.
 */
template<SuccessorProvider Transitions, PolicyBuilder Builder>
    requires std::same_as<typename Builder::Set, PackedStateSet>
          && std::move_constructible<Builder>
[[nodiscard]]
Result<typename Builder::Policy> synthesize_reachability_controller_worklist(
    const Transitions& transitions,
    const PackedStateSet& target,
    const PackedStateSet& admissible,
    Builder builder,
    std::size_t max_worklist_bytes);

/**
 * @brief Selects the reverse-index layout and fallback behavior.
 *
 * A positive budget with allow_fallback disabled returns
 * ErrorCode::resource_exhausted if the worklist does not fit.
 *
 * Index construction uses OpenMP when index_worker_count exceeds one.
 * Providers must then support concurrent queries and workspace creation.
 * The shared budget covers staging buffers. Frontier propagation runs
 * after the index is complete.
 */
template<SuccessorProvider Transitions, PolicyBuilder Builder>
    requires std::same_as<typename Builder::Set, PackedStateSet>
          && std::move_constructible<Builder>
[[nodiscard]]
Result<typename Builder::Policy> synthesize_reachability_controller_worklist(
    const Transitions& transitions,
    const PackedStateSet& target,
    const PackedStateSet& admissible,
    Builder builder,
    WorklistOptions options);

} // namespace symbolic

#include <symbolic/synthesis/reachability_controller.tpp>