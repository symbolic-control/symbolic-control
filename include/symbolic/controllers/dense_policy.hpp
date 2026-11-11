/**
 * @file dense_policy.hpp
 * @brief Immutable state-feedback policy backed by a dense command table.
 */

#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include <symbolic/controllers/policy.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/packed_state_set.hpp>

namespace symbolic {

class DensePolicyBuilder;

/**
 * @brief Dense deterministic policy over a packed winning domain.
 *
 * Stores one command identifier for each state, including state zero.
 *
 * Internal representation:
 * - Outside winning domain: command is zero.
 * - Winning terminal state: command is zero.
 * - Winning nonterminal state: command is in [1, command_count()].
 *
 * Winning-domain membership distinguishes terminal states from
 * states outside the controller's domain.
 *
 * @note Owns the winning-domain membership and command table.
 * @note Exposes no mutation after construction.
 * @note Concurrent queries are supported.
 * @note Moved-from instances may only be destroyed.
 */

class DensePolicy {
public:
    using Set = PackedStateSet;

    /**
     * @brief Constructs a policy from a domain and selected commands.
     *
     * @param winning_domain Domain owned by the resulting policy.
     * @param terminal_states States where the objective is complete.
     * @param command_count Number of commands, numbered from one.
     * @param commands Table indexed directly by StateId::value.
     * @return A structurally validated policy, or an Error.
     *
     * Required table size:
     *
     *     winning_domain.ordinary_state_count() + 1
     *
     * The size must be checked for representability before addition
     * or conversion to a storage index.
     *
     * Validation requires:
     * - command_count is positive.
     * - Domain and terminal sets are compatible.
     * - outside_state is absent from winning_domain.
     * - terminal_states is a subset of winning_domain.
     * - Every terminal state has command zero.
     * - Every winning nonterminal state has a command in
     *   [1, command_count].
     * - Every state outside winning_domain has command zero.
     *
     * For safety, terminal_states must be empty.
     * For reachability, terminal_states must describe the admissible
     * target states for the synthesized objective.
     *
     * Mathematical obligations of the caller:
     * - Every selected safety command preserves the winning domain.
     * - Every selected reachability command guarantees progress
     *   under the synthesis certificate.
     * - Domain, terminals, and commands refer to the same state
     *   encoding, command interpretation, and transition relation.
     *
     * Structural validation does not establish those obligations.
     *
     * Reported errors include:
     * - ErrorCode::incompatible_configuration for incompatible sets.
     * - ErrorCode::dimension_mismatch for incorrect table length.
     * - ErrorCode::invalid_argument for zero command_count, invalid
     *   terminal membership, or inconsistent zero-command entries.
     * - ErrorCode::invalid_identifier for commands above command_count.
     * - ErrorCode::arithmetic_overflow for unrepresentable table sizes.
     * - ErrorCode::resource_exhausted for allocation or capacity failure.
     *
     * @note Commands are copied. Input table storage need remain valid
     *       only during the call.
     * @note The terminal set is inspected but not retained.
     * @note Pass winning_domain with std::move to transfer ownership.
     *       Passing an lvalue copies it before entering the function;
     *       that copy may throw.
     * @note Moving the domain into this call consumes it even if
     *       policy construction subsequently fails.
     * @note Error construction may allocate and throw.
     */
    [[nodiscard]]
    static Result<DensePolicy> create(
        Set winning_domain,
        const Set& terminal_states,
        std::uint64_t command_count,
        std::span<const CommandId> commands);

    /**
     * @brief Copies domain membership and command storage.
     *
     * @note Allocates and may throw.
     */
    DensePolicy(const DensePolicy&) = default;

    /** @brief Transfers ownership of the policy storage. */
    DensePolicy(DensePolicy&&) noexcept = default;

    DensePolicy& operator=(const DensePolicy&) = delete;
    DensePolicy& operator=(DensePolicy&&) = delete;

    /** @brief Returns the maximum ordinary state identifier. */
    [[nodiscard]]
    std::uint64_t ordinary_state_count() const noexcept {
        return winning_domain_.ordinary_state_count();
    }

    /** @brief Returns the number of admissible commands. */
    [[nodiscard]]
    std::uint64_t command_count() const noexcept {
        return command_count_;
    }

    /**
     * @brief Returns the immutable winning domain.
     *
     * @note The reference is borrowed from this policy.
     */
    [[nodiscard]]
    const Set& winning_domain() const noexcept {
        return winning_domain_;
    }

    /**
     * @brief Returns the policy decision at a symbolic state.
     *
     * @param state Identifier in [0, ordinary_state_count()].
     * @return A decision or ErrorCode::invalid_identifier.
     *
     * Decision order:
     * 1. Validate the identifier.
     * 2. Return OutsideWinningDomain if the state is not winning.
     * 3. Return TargetReached if the stored command is zero.
     * 4. Otherwise return ApplyCommand with the stored command.
     *
     * @note State zero returns OutsideWinningDomain.
     * @note Constant-time and allocation-free on success.
     * @note Does not evaluate dynamics or advance controller memory.
     * @note Error construction may allocate and throw.
     */
    [[nodiscard]]
    Result<PolicyDecision> query(StateId state) const;

private:
    friend class DensePolicyBuilder;

    /**
     * @brief Takes ownership of structurally validated storage.
     */
    DensePolicy(
        Set winning_domain,
        std::uint64_t command_count,
        std::vector<CommandId> commands) noexcept;

    Set winning_domain_;
    std::uint64_t command_count_;
    std::vector<CommandId> commands_;
};

static_assert(StateFeedbackPolicy<DensePolicy>);

} // namespace symbolic