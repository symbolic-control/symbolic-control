/**
 * @file dense_policy_builder.hpp
 * @brief Mutable construction of an immutable dense policy.
 */

#pragma once

#include <cstdint>

#include <symbolic/controllers/detail/dense_command_table.hpp>
#include <symbolic/controllers/dense_policy.hpp>
#include <symbolic/controllers/policy_builder.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/packed_state_set.hpp>

namespace symbolic {

/**
 * @brief Builds a DensePolicy using preallocated storage.
 *
 * Representation:
 * - Unrecorded state: membership bit clear, command zero.
 * - Terminal state: membership bit set, command zero.
 * - Controlled state: membership bit set, valid nonzero command.
 *
 * Within a recording pass, each state may receive exactly one decision.
 * outside_state always remains unrecorded.
 *
 * @note Owns its recorded domain and command table.
 * @note Does not verify command correctness or reachability progress.
 * @note Concurrent mutation is not supported.
 * @note After moving or invoking finish(), only destruction is allowed.
 */
class DensePolicyBuilder {
public:
    using Set = PackedStateSet;
    using Policy = DensePolicy;

    /**
     * @brief Creates an empty builder in an existing state universe.
     *
     * @param universe_reference Set identifying the required universe.
     * @param command_count Number of commands, numbered from one.
     * @return An empty builder or an Error.
     *
     * Creates an empty compatible recorded domain and a zero-filled
     * command table indexed by StateId::value.
     *
     * The reference set's membership is ignored. The builder does
     * not retain a reference to that set.
     *
     * Validation requires:
     * - command_count > 0.
     * - The state count plus one is representable as a table size.
     * - The command table fits the container's capacity limits.
     *
     * Reported errors:
     * - ErrorCode::invalid_argument for zero command_count.
     * - ErrorCode::arithmetic_overflow for unrepresentable sizes.
     * - ErrorCode::resource_exhausted for capacity/allocation failure.
     *
     * @note Error construction may allocate and throw.
     */
    [[nodiscard]]
    static Result<DensePolicyBuilder> create(
        const Set& universe_reference,
        std::uint64_t command_count);

    DensePolicyBuilder(const DensePolicyBuilder&) = delete;
    DensePolicyBuilder& operator=(const DensePolicyBuilder&) = delete;

    DensePolicyBuilder(DensePolicyBuilder&&) noexcept = default;
    DensePolicyBuilder& operator=(DensePolicyBuilder&&) = delete;

    /** @brief Returns the maximum ordinary state identifier. */
    [[nodiscard]]
    std::uint64_t ordinary_state_count() const noexcept {
        return recorded_domain_.ordinary_state_count();
    }

    /** @brief Returns the number of admissible commands. */
    [[nodiscard]]
    std::uint64_t command_count() const noexcept {
        return command_count_;
    }

    /** @brief Tests compatibility with the builder's state universe. */
    [[nodiscard]]
    bool compatible_with(const Set& set) const noexcept {
        return recorded_domain_.compatible_with(set);
    }

    /**
     * @brief Returns the states that already have decisions.
     *
     * @note Borrowed reference; membership changes during construction.
     * @note Must not be used after moving or consuming the builder.
     */
    [[nodiscard]]
    const Set& recorded_domain() const noexcept {
        return recorded_domain_;
    }

    /**
     * @brief Records a command for one previously unrecorded state.
     *
     * @param state Ordinary state identifier.
     * @param command Command identifier in [1, command_count()].
     * @return Success or an Error.
     *
     * Rejects:
     * - State identifiers above ordinary_state_count().
     * - Command zero or commands above command_count().
     * - outside_state.
     * - Any state already carrying a decision, even an identical one.
     *
     * Out-of-range identifiers produce ErrorCode::invalid_identifier.
     * State zero and duplicate decisions produce
     * ErrorCode::invalid_argument.
     *
     * @note Validates before mutation; failure leaves the builder
     *       unchanged.
     * @note Constant-time and allocation-free on success.
     * @note The caller establishes the command's mathematical validity.
     */
    [[nodiscard]]
    Result<void> record_command(
        StateId state,
        CommandId command);

    /**
     * @brief Marks a set of previously unrecorded states as terminal.
     *
     * @param states Compatible terminal-state set.
     * @return Success or an Error.
     *
     * Validates the complete request before modifying storage:
     * - states must be compatible.
     * - states must exclude outside_state.
     * - states must be disjoint from recorded_domain().
     *
     * On success, adds states to the recorded domain. Their command
     * entries remain zero.
     *
     * Reports ErrorCode::incompatible_configuration for incompatible
     * sets and ErrorCode::invalid_argument for forbidden membership
     * or overlapping decisions.
     *
     * @note An empty compatible set is a successful no-op.
     * @note Failure leaves the builder unchanged.
     * @note Uses word-level overlap checks and union.
     * @note Does not allocate on success.
     */
    [[nodiscard]]
    Result<void> mark_terminal(const Set& states);

    /**
     * @brief Clears all command and terminal decisions, reusing storage.
     *
     * The state universe and command interpretation are preserved.
     * Does not allocate. Cost is linear in the table size.
     */
    void clear_decisions() noexcept;

    /**
     * @brief Validates completeness and transfers storage into a policy.
     *
     * @param expected_domain Exact domain the policy must implement.
     * @return An immutable DensePolicy or an Error.
     *
     * Requires:
     * - expected_domain is compatible.
     * - expected_domain excludes outside_state.
     * - recorded_domain() equals expected_domain exactly.
     *
     * Reports ErrorCode::incompatible_configuration for incompatible
     * sets and ErrorCode::invalid_argument for domain mismatch or
     * forbidden outside-state membership.
     *
     * On success, moves the recorded domain and command table into
     * DensePolicy without copying their elements.
     *
     * @note Consumes the builder on invocation, whether successful
     *       or not. Only destruction is permitted afterward.
     * @note expected_domain is inspected but not retained.
     * @note Does not allocate on success.
     * @note Checks structural completeness, not mathematical correctness.
     */
    [[nodiscard]]
    Result<Policy> finish(const Set& expected_domain) &&;

private:
    /**
     * @brief Takes ownership of validated, initially empty storage.
     */
    DensePolicyBuilder(
        Set recorded_domain,
        std::uint64_t command_count,
        detail::DenseCommandTable commands) noexcept;

    Set recorded_domain_;
    std::uint64_t command_count_;
    detail::DenseCommandTable commands_;
};

static_assert(PolicyBuilder<DensePolicyBuilder>);

} // namespace symbolic