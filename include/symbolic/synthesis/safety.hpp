/**
 * @file safety.hpp
 * @brief Greatest-fixed-point computation of the safety winning domain.
 */

#pragma once

#include <utility>

#include <symbolic/core/error.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/synthesis/predecessor.hpp>

namespace symbolic {

namespace detail {

template<PredecessorProvider Provider, class ComputePass>
[[nodiscard]]
Result<typename Provider::Set> compute_safety_fixed_point(
    const Provider& predecessor,
    const typename Provider::Set& safe,
    ComputePass compute_pass)
{
    using Set = typename Provider::Set;

    if (!predecessor.compatible_with(safe)) {
        return Result<Set>::failure(Error{
            ErrorCode::incompatible_configuration,
            "compute_safety_domain",
            "The safety set is incompatible with the predecessor provider."
        });
    }

    auto contains_outside = safe.contains(outside_state);
    if (!contains_outside) {
        return Result<Set>::failure(
            std::move(contains_outside).error());
    }

    if (contains_outside.value()) {
        return Result<Set>::failure(Error{
            ErrorCode::invalid_argument,
            "compute_safety_domain",
            "The safety specification must exclude outside_state."
        });
    }

    auto empty = safe.is_empty();
    if (!empty) {
        return Result<Set>::failure(std::move(empty).error());
    }
    if (empty.value()) {
        return predecessor.make_empty_set();
    }

    auto first_result = predecessor.make_empty_set();
    if (!first_result) {
        return Result<Set>::failure(
            std::move(first_result).error());
    }
    Set first = std::move(first_result).value();

    auto second_result = predecessor.make_empty_set();
    if (!second_result) {
        return Result<Set>::failure(
            std::move(second_result).error());
    }
    Set second = std::move(second_result).value();

    auto workspace_result = predecessor.make_workspace();
    if (!workspace_result) {
        return Result<Set>::failure(
            std::move(workspace_result).error());
    }
    auto workspace = std::move(workspace_result).value();

    // Initialize R_0 = S using the representation-independent API.
    auto initialized = first.assign_union(safe, safe);
    if (!initialized) {
        return Result<Set>::failure(
            std::move(initialized).error());
    }

    Set* current = &first;
    Set* next = &second;

    for (;;) {
        // The iterates decrease, so eliminated candidates cannot return.
        auto computed = compute_pass(*current, *next, workspace);

        if (!computed) {
            return Result<Set>::failure(
                std::move(computed).error());
        }

        auto equal = next->equals(*current);
        if (!equal) {
            return Result<Set>::failure(
                std::move(equal).error());
        }

        if (equal.value()) {
            return Result<Set>::success(std::move(*next));
        }

        // Swap buffer roles without assigning or copying their contents.
        std::swap(current, next);
    }
}

} // namespace detail

/**
 * @brief Computes the maximal symbolic safety winning domain.
 *
 * @tparam Provider A controllable predecessor provider.
 * @param predecessor Provider defining the fixed symbolic relation.
 * @param safe Symbolic safety specification S.
 * @return The completed winning domain, or an Error.
 *
 * Computes:
 *
 *     R_0     = S
 *     R_(k+1) = S intersection Pre(R_k)
 *
 * and terminates when R_(k+1) == R_k.
 *
 * On success, the returned domain R satisfies:
 * - R is a subset of S.
 * - Every state in R admits a command whose nonempty successor
 *   set is entirely contained in R.
 * - R contains every other subset of S with this property.
 *
 * Maximality is relative to the provider's symbolic relation.
 * It does not imply maximality for the original concrete dynamics.
 *
 * Validation:
 * - safe must be compatible with predecessor.
 * - safe must exclude outside_state.
 *
 * Resource behavior:
 * - Returns an empty set without a predecessor workspace when S is empty.
 * - Otherwise creates two compatible working sets and one predecessor workspace.
 * - Reuses them throughout fixed-point iteration.
 * - Backend operations may allocate according to their own contracts.
 * - No state enumeration or concrete set representation is required.
 *
 * @pre The transition relation remains unchanged during computation.
 * @pre The symbolic safety set was constructed soundly from the
 *      concrete specification.
 *
 * @note The input set is not modified.
 * @note An empty winning domain is a successful result.
 * @note Intermediate iterates are not certified invariant domains.
 *       No partial result is returned after an error.
 * @note This operation computes a domain only. Controller extraction
 *       is a separate operation.
 * @note Dependency errors are propagated. Error construction and
 *       dependency operations may throw as documented by their APIs.
 */
template<PredecessorProvider Provider>
[[nodiscard]]
Result<typename Provider::Set> compute_safety_domain(
    const Provider& predecessor,
    const typename Provider::Set& safe)
{
    return detail::compute_safety_fixed_point(
        predecessor, safe,
        [&predecessor](const auto& current, auto& next, auto& workspace) {
            return predecessor.compute(current, current, next, workspace);
        });
}

} // namespace symbolic