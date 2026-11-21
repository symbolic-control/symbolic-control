/**
 * @file product_initialization.hpp
 * @brief Construction of an initial post-label product state.
 */

#pragma once

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/specifications/automaton.hpp>
#include <symbolic/specifications/labeling.hpp>
#include <symbolic/transitions/product_state.hpp>

namespace symbolic {

/**
 * @brief Consumes the initial physical label and encodes the product state.
 *
 * @tparam Labeler Certified whole-cell labeler.
 * @tparam Automaton Deterministic finite task automaton.
 *
 * @param physical_state Initial physical symbolic state.
 * @param encoding Physical/automaton product encoding.
 * @param labeler Labeler associated with the physical partition.
 * @param automaton Task automaton.
 * @param workspace Compatible labeler workspace.
 * @return Initial encoded product state, or an Error.
 *
 * For an ordinary physical state xi:
 *
 *     label = L(xi)
 *     memory = delta(automaton.initial_state(), label)
 *     result = encoding.encode({xi, memory}).
 *
 * The resulting memory is already updated with the initial label.
 * The runtime must not consume that same observation again.
 *
 * Validation before initialization:
 * - physical_state is in [0, encoding.physical_state_count()].
 * - labeler.ordinary_state_count() matches the encoding's physical
 *   state count.
 * - automaton.state_count() matches the encoding's automaton count.
 * - Labeler and automaton alphabet sizes agree and are positive.
 *
 * Outside-state behavior:
 * - A valid physical outside_state maps directly to product outside_state.
 * - No label classification or automaton transition is performed.
 * - Configuration counts are still validated.
 *
 * Ordinary-state behavior:
 * - Classify the owned physical cell.
 * - Require UniformCellLabel.
 * - Validate the returned label identifier.
 * - Consume that label from automaton.initial_state().
 * - Encode the resulting physical/memory pair.
 *
 * Reported errors:
 * - ErrorCode::invalid_identifier for an invalid physical identifier.
 * - ErrorCode::incompatible_configuration for mismatched configuration
 *   counts or a detected workspace mismatch.
 * - ErrorCode::unsupported_configuration for NonuniformCellLabel.
 * - ErrorCode::numerical_failure for UnresolvedCellLabel.
 * - ErrorCode::internal_invariant_violation if a dependency reports
 *   success but returns an invalid label or automaton-state identifier.
 *
 * Other dependency errors are propagated with relevant context.
 *
 * Semantic obligations:
 * - The labeler uses the physical encoding and boundary ownership
 *   expected by the product configuration.
 * - Label meanings and encodings agree with the automaton.
 * - The encoding and automaton match those used for synthesis.
 * - Workspace belongs to the supplied labeler.
 *
 * Matching counts alone cannot establish these semantic associations.
 *
 * @note Does not mutate automaton memory stored elsewhere.
 * @note Does not test physical admissibility, acceptance, or winning
 *       membership. A valid encoded result is not permission to act.
 * @note Runtime must check admissibility before accepting task completion.
 * @note Inputs and workspace views are not retained.
 * @note Adds no allocation beyond dependency operations and errors.
 * @note Workspace contents are unspecified after failure.
 * @note Errors must not be converted into outside_state.
 */
template<CellLabeler Labeler, DeterministicTaskAutomaton Automaton>
[[nodiscard]]
Result<StateId> initialize_product_state(
    StateId physical_state,
    const ProductStateSpace& encoding,
    const Labeler& labeler,
    const Automaton& automaton,
    typename Labeler::Workspace& workspace);

} // namespace symbolic

#include <symbolic/transitions/product_initialization.tpp>
