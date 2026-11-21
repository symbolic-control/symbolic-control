/**
 * @file policy.hpp
 * @brief Query interface for synthesized symbolic control policies.
 */

#pragma once

#include <concepts>
#include <cstdint>
#include <variant>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/state_set.hpp>

namespace symbolic {

/**
 * @brief Instructs the runtime to apply a concrete control input.
 *
 * The concrete input is obtained by decoding command through
 * the command set associated with the synthesized policy.
 *
 * @note A successful policy query must supply an identifier in
 *       [1, policy.command_count()].
 */
struct ApplyCommand {
    CommandId command;
};

/**
 * @brief Reports completion of a terminating objective.
 *
 * No command is issued. No post-completion safety or invariance
 * guarantee is implied.
 *
 * @note Used only for states satisfying the policy's terminal
 *       condition within its admissible winning domain.
 */
struct TargetReached {};

/** @brief Why an execution stopped outside a policy's guarantee. */
enum class OutsideReason {
    outside_winning_domain, ///< The symbolic state lies outside the winning domain.
    outside_physical_domain, ///< The observation quantized to state zero.
    inadmissible, ///< The physical state violates the task's admissibility set.
    automaton_rejected ///< The consumed label led to the declared rejecting sink.
};

/**
 * @brief Reports that this policy provides no guarantee at this state.
 *
 * No command is issued. Execution adapters specify the reason when
 * they detect an exit or rejection before consulting the policy.
 */
struct OutsideWinningDomain {
    OutsideReason reason = OutsideReason::outside_winning_domain;
};

/**
 * @brief Successful outcome of a policy query.
 *
 * Each outcome has distinct semantics; neither termination nor
 * domain rejection is encoded as an invalid command identifier.
 *
 * @note Default construction selects OutsideWinningDomain.
 * @note Storage is independent of the policy's internal representation.
 */
using PolicyDecision = std::variant<
    OutsideWinningDomain,
    TargetReached,
    ApplyCommand>;

/**
 * @brief Requirements for a deterministic symbolic state-feedback policy.
 *
 * A policy selects at most one command for each symbolic state.
 * It may use a dense table, compressed mapping, decision diagram,
 * or another representation.
 *
 * Required associated type:
 * - Set: a state-set type satisfying StateSet.
 *
 * Required operations:
 * - ordinary_state_count(): maximum ordinary state identifier.
 * - command_count(): number of admissible commands.
 * - winning_domain(): borrowed immutable view of the certified domain.
 * - query(state): command, termination, domain rejection, or Error.
 *
 * Query contract:
 * - Identifiers above ordinary_state_count() produce
 *   ErrorCode::invalid_identifier.
 * - Valid identifiers outside winning_domain() produce
 *   OutsideWinningDomain.
 * - States inside winning_domain() produce ApplyCommand or
 *   TargetReached, according to the objective.
 * - ApplyCommand contains an identifier in [1, command_count()].
 * - State zero is excluded from the winning domain and produces
 *   OutsideWinningDomain.
 *
 * Safety-policy obligations:
 * - Every winning state produces ApplyCommand.
 * - The selected command has a nonempty successor set entirely
 *   contained in the winning domain.
 * - TargetReached is never returned.
 *
 * Reachability-policy obligations:
 * - TargetReached is returned exactly on the admissible terminal
 *   states represented by the policy.
 * - Other winning states produce ApplyCommand.
 * - Selected commands guarantee finite-time arrival at the target.
 * - A sufficient certificate is a nonnegative integer rank that
 *   strictly decreases along every selected-command transition
 *   before termination.
 *
 * Merely keeping successors inside the reachability winning domain
 * does not establish progress.
 *
 * Configuration contract:
 * - State and command interpretations remain fixed.
 * - The winning domain and query decisions refer to the same
 *   synthesis result and symbolic transition relation.
 * - The runtime must use the associated quantizer and command
 *   decoding configuration.
 * - Matching identifier counts alone does not establish compatibility.
 *
 * Winning-domain access:
 * - winning_domain() returns a reference valid during the policy's
 *   documented lifetime.
 * - Its membership remains unchanged while the policy is in use.
 * - Its ordinary state count matches ordinary_state_count().
 *
 * @note This concept checks signatures, not synthesis correctness.
 * @note Querying does not advance an automaton or mutate controller
 *       memory. A stateful controller will use a separate interface.
 * @note A policy chooses a permitted command; no cost optimality or
 *       inclusion of every permitted command is implied.
 * @note Internal failures must return Error, not domain rejection.
 * @note Implementations must document allocation, ownership, and
 *       thread-safety guarantees.
 * @note Error construction may allocate and throw.
 */
template<class Policy>
concept StateFeedbackPolicy =
    requires {
        typename Policy::Set;
        requires StateSet<typename Policy::Set>;
    }
    && requires(
        const Policy& policy,
        StateId state)
{
    { policy.ordinary_state_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { policy.command_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { policy.winning_domain() }
        noexcept -> std::same_as<const typename Policy::Set&>;

    { policy.query(state) }
        -> std::same_as<Result<PolicyDecision>>;
};

} // namespace symbolic