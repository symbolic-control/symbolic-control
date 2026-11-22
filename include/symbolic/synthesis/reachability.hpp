/**
 * @file reachability.hpp
 * @brief Least-fixed-point computation of a reachability winning domain.
 */

#pragma once

#include <concepts>
#include <utility>

#include <symbolic/core/error.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/detail/packed_state_set_word_writer.hpp>
#include <symbolic/synthesis/predecessor.hpp>
#include <symbolic/synthesis/reachability_set_updates.hpp>

namespace symbolic {

/**
 * @brief Computes the maximal symbolic reachability winning domain.
 *
 * @tparam Provider A controllable predecessor provider.
 * @param predecessor Provider defining the fixed symbolic relation.
 * @param target Symbolic target specification T.
 * @param admissible States D permitted before and at target arrival.
 * @param updates Fused word updates are available with PackedStateSet.
 * @return The completed winning domain, or an Error.
 *
 * Computes:
 *
 *     R_0     = T intersection D
 *     R_(k+1) = R_k union (D intersection Pre(R_k))
 *
 * and terminates when R_(k+1) == R_k.
 *
 * On success, the returned set contains exactly the states from
 * which some controller guarantees finite-time arrival in T
 * while remaining in D until arrival, for every symbolic successor.
 *
 * Target arrival terminates the objective:
 * - States in T intersection D win immediately.
 * - No command is required at those states.
 * - No post-arrival invariance guarantee is provided.
 *
 * Maximality is relative to the provider's fixed symbolic relation,
 * not necessarily to the original concrete dynamics.
 *
 * Validation:
 * - target and admissible must be compatible with predecessor
 *   and with each other.
 * - admissible must exclude outside_state.
 * - Target states outside admissible are ignored through intersection.
 *
 * Resource behavior:
 * - Returns the initial set without allocating a second set or a
 *   predecessor workspace when the initial set is empty.
 * - Otherwise creates two compatible working sets and one predecessor workspace.
 * - Reuses them throughout iteration.
 * - Backend operations may allocate under their own contracts.
 * - Requires no state enumeration or specific set representation.
 *
 * @pre The transition relation remains unchanged during computation.
 * @pre Symbolic target and admissible sets were constructed soundly
 *      from their concrete specifications.
 *
 * @note Inputs are not modified.
 * @note An empty winning domain is a successful result.
 * @note Errors are propagated without returning a partial domain.
 * @note This function does not retain ranks, intermediate layers,
 *       or command witnesses.
 * @note Remaining inside the final domain alone is insufficient
 *       to guarantee progress toward the target.
 * @note Error construction and dependency operations may throw
 *       as documented by their APIs.
 */
template<PredecessorProvider Provider>
[[nodiscard]]
Result<typename Provider::Set> compute_reachability_domain(
    const Provider& predecessor,
    const typename Provider::Set& target,
    const typename Provider::Set& admissible,
    ReachabilitySetUpdates updates)
{
    using Set = typename Provider::Set;
    constexpr auto operation = "compute_reachability_domain";
    if (updates != ReachabilitySetUpdates::separate && updates != ReachabilitySetUpdates::fused) {
        return Result<Set>::failure({
            ErrorCode::invalid_argument, operation, "Unknown reachability set updates."
        });
    }
    const bool fused = updates == ReachabilitySetUpdates::fused;
    if (fused && !std::same_as<Set, PackedStateSet>) {
        return Result<Set>::failure({
            ErrorCode::unsupported_configuration, operation, "Fused updates require PackedStateSet."
        });
    }

    if (!predecessor.compatible_with(target)
        || !predecessor.compatible_with(admissible)
        || !target.compatible_with(admissible)) {
        return Result<Set>::failure(Error{
            ErrorCode::incompatible_configuration,
            "compute_reachability_domain",
            "The target and admissible sets must share the provider's universe."
        });
    }

    auto contains_outside = admissible.contains(outside_state);
    if (!contains_outside) {
        return Result<Set>::failure(
            std::move(contains_outside).error());
    }

    if (contains_outside.value()) {
        return Result<Set>::failure(Error{
            ErrorCode::invalid_argument,
            "compute_reachability_domain",
            "The admissible domain must exclude outside_state."
        });
    }

    auto first_result = predecessor.make_empty_set();
    if (!first_result) {
        return Result<Set>::failure(
            std::move(first_result).error());
    }
    Set first = std::move(first_result).value();

    // Initialize R_0 = T intersection D.
    auto initialized = first.assign_intersection(target, admissible);
    if (!initialized) {
        return Result<Set>::failure(
            std::move(initialized).error());
    }

    auto empty = first.is_empty();
    if (!empty) {
        return Result<Set>::failure(
            std::move(empty).error());
    }

    // With nonempty-successor predecessor semantics, Pre(empty) is empty.
    if (empty.value()) {
        return Result<Set>::success(std::move(first));
    }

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

    Set* current = &first;
    Set* next = &second;

    for (;;) {
        // Compute D intersection Pre(R_k).
        auto computed = predecessor.compute(
            *current,
            admissible,
            *next,
            workspace);

        if (!computed) {
            return Result<Set>::failure(
                std::move(computed).error());
        }

        if constexpr (std::same_as<Set, PackedStateSet>) {
            if (fused) {
                // Merge into the current domain and check convergence at once.
                if (!detail::PackedStateSetWordWriter::unite_and_check_growth(*current, *next)) {
                    return Result<Set>::success(std::move(*current));
                }
                continue;
            }
        }

        // Form R_(k+1), preserving previously winning states.
        auto united = next->assign_union(*next, *current);
        if (!united) {
            return Result<Set>::failure(
                std::move(united).error());
        }

        auto equal = next->equals(*current);
        if (!equal) {
            return Result<Set>::failure(
                std::move(equal).error());
        }

        if (equal.value()) {
            return Result<Set>::success(std::move(*next));
        }

        std::swap(current, next);
    }
}

template<PredecessorProvider Provider>
[[nodiscard]]
Result<typename Provider::Set> compute_reachability_domain(
    const Provider& predecessor,
    const typename Provider::Set& target,
    const typename Provider::Set& admissible)
{
    return compute_reachability_domain(
        predecessor, target, admissible, ReachabilitySetUpdates::separate);
}

} // namespace symbolic