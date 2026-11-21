/**
 * @file initial_domain.hpp
 * @brief Physical initial domain of an automaton-product controller.
 */

#pragma once

#include <concepts>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/state_set.hpp>
#include <symbolic/specifications/automaton.hpp>
#include <symbolic/specifications/labeling.hpp>
#include <symbolic/transitions/product_initialization.hpp>
#include <symbolic/transitions/product_state.hpp>

namespace symbolic {

/**
 * @brief Computes physical states whose initialized product states win.
 *
 * @tparam Labeler Certified whole-cell labeler. Its Set type is used
 *                 for the physical admissible and output domains.
 * @tparam Automaton Deterministic finite task automaton.
 * @tparam ProductSet Representation of the product winning domain.
 *
 * @param encoding Physical/automaton product encoding.
 * @param labeler Labeler associated with the physical partition.
 * @param automaton Automaton used to define the task.
 * @param physical_admissible Physical admissible set D.
 * @param product_winning Completed product winning domain.
 * @return An owned physical initial-domain set, or an Error.
 *
 * Computes:
 *
 *     Q_0 = {
 *         xi in D :
 *         encode(xi, delta(initial_state, L(xi)))
 *         belongs to product_winning
 *     }.
 *
 * Construction:
 * - Create an empty set compatible with physical_admissible.
 * - Create and reuse one labeler workspace.
 * - For each state in physical_admissible, initialize its product
 *   state using initialize_product_state().
 * - Insert the physical state exactly when that initialized
 *   product state belongs to product_winning.
 *
 * The initial label is consumed exactly once per initialization.
 * No search over alternative automaton memories is performed.
 *
 * Validation:
 * - labeler is compatible with physical_admissible.
 * - Physical-set and labeler state counts match encoding.
 * - Product-set state count matches encoding.
 * - Automaton state count matches encoding.
 * - Labeler and automaton alphabet sizes agree and are positive.
 * - physical_admissible and product_winning exclude outside_state.
 *
 * Semantic obligations:
 * - physical_admissible uses the physical partition and encoding
 *   associated with labeler.
 * - product_winning uses the supplied product encoding.
 * - Automaton and label meanings match those used in synthesis.
 * - product_winning is a completed, valid winning domain for that
 *   configuration and objective.
 * - The physical and product universe identities remain distinct.
 *
 * Matching counts alone cannot establish these associations or
 * prove that product_winning is a valid synthesis result.
 *
 * Failure behavior:
 * - Incompatible universes or configuration counts produce
 *   ErrorCode::incompatible_configuration.
 * - Forbidden outside-state membership produces
 *   ErrorCode::invalid_argument.
 * - Label, initialization, allocation, and set-operation errors
 *   are propagated with the relevant physical state where available.
 * - Nonuniform or unresolved labels are errors, as specified by
 *   initialize_product_state(); affected states are not silently omitted.
 * - No partial initial domain is returned after failure.
 *
 * @note The output is a subset of physical_admissible and excludes zero.
 * @note Empty output is a successful result.
 * @note Inputs are not modified or retained.
 * @note No transition evaluation or new controller synthesis is required.
 * @note Working storage consists of the output set and labeler workspace.
 * @note Scalar construction requires checked Set::set(); symbolic
 *       backends may provide bulk construction separately.
 * @note Any conservative limitations of the supplied specification or
 *       winning domain are inherited by the result.
 * @note Error construction and dependency operations may throw.
 */
template<
    CellLabeler Labeler,
    DeterministicTaskAutomaton Automaton,
    StateSet ProductSet>
    requires requires(
        typename Labeler::Set& set,
        StateId state)
    {
        { set.set(state, true) } -> std::same_as<Result<void>>;
    }
[[nodiscard]]
Result<typename Labeler::Set> compute_initial_domain(
    const ProductStateSpace& encoding,
    const Labeler& labeler,
    const Automaton& automaton,
    const typename Labeler::Set& physical_admissible,
    const ProductSet& product_winning);

} // namespace symbolic

#include <symbolic/synthesis/initial_domain.tpp>
