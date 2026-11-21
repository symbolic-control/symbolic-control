/**
 * @file product_specification.hpp
 * @brief Admissible and target sets for automaton-product reachability.
 */

#pragma once

#include <concepts>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/state_set.hpp>
#include <symbolic/specifications/automaton.hpp>
#include <symbolic/transitions/product_state.hpp>

namespace symbolic {

/**
 * @brief Symbolic reachability specification over a product universe.
 *
 * Both sets share the same product-state interpretation and exclude
 * outside_state. target is a subset of admissible.
 */
template<StateSet Set>
struct ProductSpecification {
    /** @brief Physical admissibility lifted over all automaton states. */
    Set admissible;

    /** @brief Admissible pairs with accepting automaton memory. */
    Set target;
};

/**
 * @brief Constructs product admissible and accepting sets.
 *
 * @tparam Automaton Deterministic finite task automaton.
 * @tparam PhysicalSet Representation of physical admissible states.
 * @tparam ProductSet Writable representation of product-state sets.
 *
 * @param encoding Physical/automaton pair encoding.
 * @param automaton Automaton defining accepting states.
 * @param physical_admissible Physical admissible set D.
 * @param product_universe Reference set identifying the product universe.
 * @return Owned admissible and target sets, or an Error.
 *
 * Constructs:
 *
 *     admissible = {
 *         encode(xi, psi) :
 *         xi belongs to physical_admissible,
 *         psi is a valid automaton state
 *     }
 *
 *     target = {
 *         encode(xi, psi) :
 *         xi belongs to physical_admissible,
 *         psi is accepting
 *     }.
 *
 * Both output sets exclude outside_state.
 *
 * Validation:
 * - physical_admissible.ordinary_state_count() equals the encoding's
 *   physical_state_count().
 * - automaton.state_count() equals the encoding's
 *   automaton_state_count().
 * - product_universe.ordinary_state_count() equals the encoding's
 *   ordinary_state_count().
 * - physical_admissible excludes outside_state.
 *
 * The membership of product_universe is ignored. Output sets are
 * created through its make_empty() operation and preserve its identity.
 *
 * Semantic obligations:
 * - physical_admissible uses the physical encoding expected by encoding.
 * - product_universe uses the corresponding product encoding.
 * - automaton is the automaton used by the product-transition provider.
 * - Physical and product universe identities are kept distinct.
 *
 * Counts alone cannot establish these semantic associations.
 *
 * Interpretation:
 * - Automaton memory is interpreted after consuming the current label.
 * - No label is consumed by this operation.
 * - All valid memory states are represented, including combinations
 *   not reachable from the designated initial automaton state.
 * - Initial-state consistency is handled separately.
 * - Nonaccepting rejecting-sink pairs remain admissible, but are not
 *   targets. Under correct product transitions they cannot be winning.
 *
 * Resource behavior:
 * - Allocates two output sets.
 * - Requires no transition evaluation or stored transition relation.
 * - A scalar implementation may enumerate physical states and lift
 *   their membership across automaton states.
 * - Backend-specific implementations may use bulk operations.
 * - Identifier iteration and size calculations must avoid overflow.
 *
 * Failure behavior:
 * - Inconsistent counts produce ErrorCode::dimension_mismatch.
 * - A detected shared universe produces ErrorCode::incompatible_configuration.
 * - outside_state in physical_admissible produces
 *   ErrorCode::invalid_argument.
 * - Set, automaton, and encoding errors are propagated.
 * - No partial specification is returned after failure.
 *
 * @note Inputs are not modified or retained.
 * @note Empty physical admissibility produces two empty sets.
 * @note An automaton with no accepting states produces an empty target.
 * @note Conservative limitations of physical_admissible are inherited
 *       by the product specification and must remain documented.
 * @note Error construction and dependency operations may throw.
 */
template<
    DeterministicTaskAutomaton Automaton,
    StateSet PhysicalSet,
    StateSet ProductSet>
    requires requires(ProductSet& set, StateId state) {
        { set.set(state, true) } -> std::same_as<Result<void>>;
    }
[[nodiscard]]
Result<ProductSpecification<ProductSet>> make_product_specification(
    const ProductStateSpace& encoding,
    const Automaton& automaton,
    const PhysicalSet& physical_admissible,
    const ProductSet& product_universe);

} // namespace symbolic

#include <symbolic/specifications/product_specification.tpp>
