/**
 * @file safety_controller.hpp
 * @brief Synthesis of a deterministic safety controller.
 */

#pragma once

#include <concepts>

#include <symbolic/controllers/policy_builder.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/synthesis/command_witness.hpp>
#include <symbolic/synthesis/predecessor.hpp>

namespace symbolic {

/**
 * @brief Synthesizes a controller for the maximal symbolic safety domain.
 *
 * @tparam Provider Implements both predecessor computation and command
 *                  witness extraction for the same transition relation.
 * @tparam Builder Constructs the resulting immutable policy.
 *
 * @param provider Fixed symbolic predecessor and witness provider.
 * @param safe Symbolic safety specification S.
 * @param builder Empty policy builder, consumed by this operation.
 * @return A completed safety policy, or an Error.
 *
 * Domain computation:
 *
 *     R_0     = S
 *     R_(k+1) = S intersection Pre(R_k).
 *
 * Iteration continues until the greatest fixed point R* is reached.
 * The implementation may reuse compute_safety_domain().
 *
 * Command extraction:
 *
 * For every state xi in R*, obtain a command sigma satisfying:
 *
 *     g(xi, sigma) is nonempty
 *     and g(xi, sigma) is a subset of R*.
 *
 * Record exactly one such command per winning state.
 * No state is marked terminal.
 *
 * Finalization:
 * - Finalize the builder against R*.
 * - The resulting policy's winning domain is exactly R*.
 * - Every winning state returns ApplyCommand.
 * - Every valid state outside R* returns OutsideWinningDomain.
 * - TargetReached is never returned.
 *
 * Validation before synthesis:
 * - safe is compatible with provider and builder.
 * - State counts agree.
 * - Provider and builder command counts agree and are positive.
 * - safe excludes outside_state.
 * - builder.recorded_domain() is empty.
 *
 * Mathematical obligations:
 * - provider.compute() and provider.find() use the same fixed
 *   transition relation and command interpretation.
 * - safe soundly represents the concrete safety specification.
 * - The builder uses the provider's state and command encodings.
 *
 * Matching dimensions and counts alone cannot establish these
 * semantic obligations.
 *
 * Failure behavior:
 * - Propagate domain-computation, witness, and builder errors.
 * - An empty witness for a state in R* produces
 *   ErrorCode::internal_invariant_violation: it contradicts the
 *   completed predecessor computation.
 * - Never omit such a state, substitute an arbitrary command,
 *   or return a partially constructed policy.
 *
 * Expected validation errors:
 * - ErrorCode::incompatible_configuration for incompatible sets,
 *   state counts, or command counts.
 * - ErrorCode::invalid_argument for outside_state in safe,
 *   a nonempty builder, or zero available commands.
 *
 * Resource and ownership contract:
 * - provider and safe are borrowed for this call only.
 * - Their configuration and membership remain unchanged.
 * - builder is owned by this operation and consumed even on failure.
 * - Working sets and provider workspace may allocate.
 * - Witness-extraction workspace is reused across queries.
 * - No full transition relation needs to be materialized.
 *
 * The returned policy must not borrow temporary synthesis storage.
 * Any external backend-context lifetime requirements remain those
 * documented by its concrete policy implementation.
 *
 * @note An empty winning domain produces a valid empty policy.
 * @note Maximality refers to the winning domain for the selected
 *       symbolic relation, not to the concrete system.
 * @note The policy selects one valid command per winning state;
 *       it need not contain every permitted command.
 * @note No cost optimality is implied.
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
Result<typename Builder::Policy> synthesize_safety_controller(
    const Provider& provider,
    const typename Provider::Set& safe,
    Builder builder);

}
#include <symbolic/synthesis/safety_controller.tpp>