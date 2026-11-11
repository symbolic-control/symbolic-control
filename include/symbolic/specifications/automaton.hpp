/**
 * @file automaton.hpp
 * @brief Deterministic finite automata for terminating task specifications.
 */

#pragma once

#include <concepts>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/specifications/labeling.hpp>

namespace symbolic {

/**
 * @brief Interface for a deterministic finite task automaton.
 *
 * State identifiers are in [0, state_count()).
 * Label identifiers are in [0, alphabet_size()).
 *
 * The transition function is total and deterministic: every valid
 * state-label pair has exactly one successor.
 *
 * Acceptance semantics:
 * - Reaching an accepting state completes the task.
 * - This interface does not express Buchi or other infinite-run
 *   acceptance conditions.
 * - Nonaccepting states are not necessarily rejecting: they may
 *   still lead to acceptance.
 *
 * An optional rejecting sink is nonaccepting and transitions to
 * itself for every label.
 *
 * Runtime convention:
 * - initial_state() returns memory before consuming the first label.
 * - The runtime consumes the initial observation's label before
 *   checking acceptance or selecting a command.
 * - Each subsequent observation contributes exactly one label.
 * - Admissibility is checked before task completion is accepted.
 *
 * @note The automaton object stores no mutable execution memory.
 * @note Label meanings must agree with the associated labeler.
 *       Equal alphabet sizes alone do not establish compatibility.
 * @note This concept checks signatures, not semantic correctness.
 */
template<class Automaton>
concept DeterministicTaskAutomaton =
    requires(
        const Automaton& automaton,
        AutomatonStateId state,
        LabelId label)
{
    { automaton.state_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { automaton.alphabet_size() }
        noexcept -> std::same_as<std::uint64_t>;

    { automaton.initial_state() }
        noexcept -> std::same_as<AutomatonStateId>;

    { automaton.rejecting_sink() }
        noexcept -> std::same_as<std::optional<AutomatonStateId>>;

    { automaton.is_accepting(state) }
        -> std::same_as<Result<bool>>;

    { automaton.next(state, label) }
        -> std::same_as<Result<AutomatonStateId>>;
};

/**
 * @brief Immutable DFA stored as a dense transition table.
 *
 * Table layout is state-major:
 *
 *     transitions[state * alphabet_size + label].
 *
 * The same automaton may be shared by synthesis and multiple
 * runtime controllers, each maintaining its own automaton state.
 *
 * @note Owns copies of its transition and acceptance data.
 * @note Concurrent queries are supported.
 * @note Moved-from instances may only be destroyed.
 */
class DenseDfa {
public:
    /**
     * @brief Copies and validates a complete deterministic automaton.
     *
     * @param state_count Number of automaton states.
     * @param alphabet_size Number of label symbols.
     * @param initial_state Memory before consuming the first label.
     * @param transitions Complete state-major transition table.
     * @param accepting_states Identifiers of accepting states.
     * @param rejecting_sink Optional nonaccepting absorbing state.
     * @return A validated automaton or an Error.
     *
     * Validation requires:
     * - state_count and alphabet_size are positive.
     * - Each count is at most 2^32, matching identifier capacity.
     * - The transition-table element count is representable.
     * - transitions.size() equals state_count * alphabet_size.
     * - initial_state and every successor identifier are valid.
     * - Every accepting identifier is valid and appears only once.
     * - If provided, rejecting_sink is valid, nonaccepting, and
     *   transitions to itself for every label.
     *
     * Empty accepting sets are allowed.
     * Unreachable automaton states are allowed.
     *
     * Accepting states need not be absorbing. Execution terminates
     * on acceptance, but their transition rows must still be supplied
     * so that the transition function remains total.
     *
     * Reported errors:
     * - ErrorCode::invalid_argument for invalid counts, duplicate
     *   accepting states, or an invalid rejecting-sink declaration.
     * - ErrorCode::invalid_identifier for out-of-range identifiers.
     * - ErrorCode::dimension_mismatch for incorrect table length.
     * - ErrorCode::arithmetic_overflow for unrepresentable size products.
     * - ErrorCode::resource_exhausted for allocation or capacity failure.
     *
     * @note Input spans need remain valid only during this call.
     * @note No labels or transitions are inferred from missing entries.
     * @note The caller supplies the alphabet's semantic interpretation.
     * @note Error construction may allocate and throw.
     */
    [[nodiscard]]
    static Result<DenseDfa> create(
        std::uint64_t state_count,
        std::uint64_t alphabet_size,
        AutomatonStateId initial_state,
        std::span<const AutomatonStateId> transitions,
        std::span<const AutomatonStateId> accepting_states,
        std::optional<AutomatonStateId> rejecting_sink = std::nullopt);

    /**
     * @brief Copies the complete automaton.
     *
     * @note Allocates and may throw.
     */
    DenseDfa(const DenseDfa&) = default;

    /** @brief Transfers ownership of automaton storage. */
    DenseDfa(DenseDfa&&) noexcept = default;

    DenseDfa& operator=(const DenseDfa&) = delete;
    DenseDfa& operator=(DenseDfa&&) = delete;

    /** @brief Returns the number of automaton states. */
    [[nodiscard]]
    std::uint64_t state_count() const noexcept {
        return state_count_;
    }

    /** @brief Returns the number of label symbols. */
    [[nodiscard]]
    std::uint64_t alphabet_size() const noexcept {
        return alphabet_size_;
    }

    /**
     * @brief Returns memory before the first observation is consumed.
     *
     * @note The runtime must still process the initial state's label.
     */
    [[nodiscard]]
    AutomatonStateId initial_state() const noexcept {
        return initial_state_;
    }

    /** @brief Returns the designated rejecting sink, if supplied. */
    [[nodiscard]]
    std::optional<AutomatonStateId> rejecting_sink() const noexcept {
        return rejecting_sink_;
    }

    /**
     * @brief Tests whether an automaton state is accepting.
     *
     * @return Acceptance or ErrorCode::invalid_identifier.
     *
     * @note Constant-time and allocation-free on success.
     * @note This query does not check physical-state admissibility.
     */
    [[nodiscard]]
    Result<bool> is_accepting(AutomatonStateId state) const;

    /**
     * @brief Evaluates one automaton transition.
     *
     * @param state Current automaton memory.
     * @param label Symbol to consume.
     * @return Successor memory or ErrorCode::invalid_identifier.
     *
     * Validates both identifiers before indexing the transition table.
     *
     * @note Constant-time and allocation-free on success.
     * @note Does not modify this automaton or retain execution memory.
     * @note Error construction may allocate and throw.
     */
    [[nodiscard]]
    Result<AutomatonStateId> next(
        AutomatonStateId state,
        LabelId label) const;

private:
    /**
     * @brief Takes ownership of validated automaton storage.
     */
    DenseDfa(
        std::uint64_t state_count,
        std::uint64_t alphabet_size,
        AutomatonStateId initial_state,
        std::optional<AutomatonStateId> rejecting_sink,
        std::vector<AutomatonStateId> transitions,
        std::vector<std::uint8_t> accepting) noexcept;

    std::uint64_t state_count_;
    std::uint64_t alphabet_size_;

    AutomatonStateId initial_state_;
    std::optional<AutomatonStateId> rejecting_sink_;

    std::vector<AutomatonStateId> transitions_;

    // One acceptance flag per automaton state; values are zero or one.
    std::vector<std::uint8_t> accepting_;
};

static_assert(DeterministicTaskAutomaton<DenseDfa>);

} // namespace symbolic