/**
 * @file ids.hpp
 * @brief Strong identifier types for symbolic states, commands, and automata.
 */

#pragma once

#include <cstdint>

namespace symbolic {

/**
 * @brief Identifies a symbolic state within a configured abstraction.
 *
 * Ordinary cells use identifiers from 1 through the grid's cell count.
 * Value 0 denotes the outside-domain state.
 *
 * @note This wrapper does not validate the identifier against a grid.
 * @note Always initialize explicitly, for example StateId{42}.
 */
struct StateId {
    std::uint64_t value; ///< Underlying symbolic state identifier.

    /**
     * @brief Compares the underlying identifier values.
     * @return True if both identifiers have the same value.
     * @note Comparison does not check that the abstractions are compatible.
     */
    bool operator==(const StateId&) const = default;
};

/**
 * @brief Identifies a command within a configured input alphabet.
 *
 * Valid identifiers range from 1 through the alphabet's command count.
 * Value 0 is invalid.
 *
 * @note This wrapper does not validate the identifier against an alphabet.
 * @note Always initialize explicitly, for example CommandId{3}.
 */
struct CommandId {
    std::uint64_t value; ///< Underlying symbolic command identifier.

    /**
     * @brief Compares the underlying identifier values.
     * @return True if both identifiers have the same value.
     * @note Comparison does not check that the input alphabets are compatible.
     */
    bool operator==(const CommandId&) const = default;
};

/**
 * @brief Identifies a state within a configured finite-state automaton.
 *
 * Automaton states use zero-based identifiers. Value 0 may be valid;
 * it does not inherently signify initialization, rejection, or acceptance.
 *
 * @note This wrapper does not validate the identifier against an automaton.
 * @note Always initialize explicitly, for example AutomatonStateId{0}.
 */
struct AutomatonStateId {
    std::uint32_t value; ///< Underlying automaton state identifier.

    /**
     * @brief Compares the underlying identifier values.
     * @return True if both identifiers have the same value.
     * @note Comparison does not check that the automata are compatible.
     */
    bool operator==(const AutomatonStateId&) const = default;
};

/**
 * @brief Symbolic state representing an exit from the modeled domain.
 *
 * Domain membership is evaluated after periodic normalization.
 * This value must not represent an unknown state or a computation failure.
 */
inline constexpr StateId outside_state{0};

} 