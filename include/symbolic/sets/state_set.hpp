/**
 * @file state_set.hpp
 * @brief Representation-independent interface for symbolic state sets.
 */

#pragma once

#include <concepts>
#include <cstdint>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>

namespace symbolic {

/**
 * @brief Requirements for an exact set of symbolic states.
 *
 * The universe consists of identifiers:
 *
 *     {0, ..., ordinary_state_count()}.
 *
 * Identifier zero denotes outside_state. Its membership is explicit:
 * the container does not automatically include or exclude it.
 *
 * Implementations may use packed bits, sparse storage, decision
 * diagrams, or another exact representation.
 *
 * No iteration interface or underlying storage format is required.
 *
 * Universe compatibility:
 * - Sets must use the same state interpretation and encoding.
 * - Equal state counts alone do not establish compatibility.
 * - Backend-specific requirements must also hold, such as compatible
 *   decision-diagram managers and variable encodings.
 * - compatible_with() reports whether direct operations are supported.
 * - Compatibility is an equivalence relation among usable sets.
 *
 * Required queries:
 * - ordinary_state_count(): maximum ordinary state identifier.
 * - compatible_with(other): whether direct set operations are valid.
 * - contains(state): exact membership, or invalid_identifier.
 * - is_empty(): whether the represented set is empty.
 * - equals(other): exact set equality, or a compatibility error.
 *
 * Required construction operation:
 * - make_empty(): creates an independent empty set in the same
 *   universe and compatible backend context.
 *
 * Required mutation operations:
 * - assign_union(a, b): replaces this set by a union b.
 * - assign_intersection(a, b): replaces this set by a intersection b.
 * - assign_difference(a, b): replaces this set by a minus b.
 *
 * Mutation contract:
 * - Destination and operands must be compatible.
 * - Destination may be the same object as either or both operands.
 * - Results use operand values as they were before the operation.
 * - Other distinct set objects retain their represented values,
 *   even if the backend shares internal storage.
 * - On success, the result is exact.
 * - On failure, the destination remains usable with unchanged
 *   universe/context, but its membership is unspecified.
 *
 * Expected errors:
 * - ErrorCode::invalid_identifier for membership queries beyond
 *   ordinary_state_count().
 * - ErrorCode::incompatible_configuration for incompatible sets.
 * - ErrorCode::resource_exhausted for insufficient backend resources.
 * - ErrorCode::backend_failure for backend operation failures.
 *
 * @note No approximation is permitted in these set operations.
 * @note Bulk operations may allocate. A packed-bitset implementation
 *       can provide stronger allocation guarantees separately.
 * @note Backend limits must report failure rather than silently
 *       dropping states or truncating the universe.
 * @note ordinary_state_count() excludes state zero. Implementations
 *       must avoid overflow when calculating storage for the universe.
 * @note Copies, if supported, must have independent value semantics.
 *       Internal immutable storage may be shared.
 * @note Backend context lifetime and thread-safety requirements must
 *       be documented by the implementation.
 * @note Moved-from objects need only support destruction unless the
 *       implementation documents additional operations.
 * @note Error construction may allocate and throw.
 */
template<class Set>
concept StateSet =
    std::move_constructible<Set>
    && requires(
        const Set& a,
        const Set& b,
        Set& output,
        StateId state)
{
    { a.ordinary_state_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { a.compatible_with(b) }
        noexcept -> std::same_as<bool>;

    { a.contains(state) }
        -> std::same_as<Result<bool>>;

    { a.is_empty() }
        -> std::same_as<Result<bool>>;

    { a.equals(b) }
        -> std::same_as<Result<bool>>;

    { a.make_empty() }
        -> std::same_as<Result<Set>>;

    { output.assign_union(a, b) }
        -> std::same_as<Result<void>>;

    { output.assign_intersection(a, b) }
        -> std::same_as<Result<void>>;

    { output.assign_difference(a, b) }
        -> std::same_as<Result<void>>;
};

} // namespace symbolic