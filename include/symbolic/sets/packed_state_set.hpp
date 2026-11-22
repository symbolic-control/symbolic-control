/**
 * @file packed_state_set.hpp
 * @brief Dense symbolic state sets stored as packed 64-bit words.
 */

#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/state_set.hpp>

namespace symbolic {

enum class PackedSetSimd {
    off,    ///< Uses the ordinary loops with the compiler's normal optimization.
    openmp  ///< Enables explicit OpenMP SIMD for eligible packed word operations.
};

namespace detail {
struct PackedStateSetWordWriter;
}

/**
 * @brief Exact state set backed by contiguous 64-bit words.
 *
 * Represents a subset of {0, ..., ordinary_state_count()}.
 *
 * State s is stored in:
 *
 *     words[s / 64], at bit position s % 64.
 *
 * State zero is represented explicitly. Unused high bits in the
 * final word are always zero.
 *
 * Compatibility is established by a shared universe identity,
 * not merely by equal state counts.
 *
 * @note Copies have independent membership storage but share the
 *       immutable universe identity.
 * @note Concurrent read operations are supported. Concurrent
 *       mutation of the same object requires synchronization,
 *       even when different bits are being changed.
 * @note Moved-from objects may only be destroyed.
 */
class PackedStateSet {
public:
    using Word = std::uint64_t;

    /**
     * @brief Creates an empty set with a fresh universe identity.
     *
     * @param ordinary_state_count Maximum ordinary state identifier.
     * @return An empty set or an Error.
     *
     * A count of zero represents the universe containing only
     * outside_state.
     *
     * Storage requires ordinary_state_count / 64 + 1 words.
     * Allocation-size arithmetic and container limits are checked.
     *
     * Reported errors include:
     * - ErrorCode::arithmetic_overflow for unrepresentable storage sizes.
     * - ErrorCode::resource_exhausted for capacity or allocation failure.
     *
     * @note Separate calls create incompatible universe identities,
     *       even when their state counts are equal.
     * @note Use make_empty() to create additional compatible sets.
     * @note The caller associates this identity with one fixed state
     *       interpretation; that interpretation must not change.
     * @note Error construction may itself allocate and throw.
     */
    [[nodiscard]]
    static Result<PackedStateSet> create(
        std::uint64_t ordinary_state_count);

    /**
     * @brief Creates a universe with a selectable packed-word SIMD mode.
     *
     * Compatible sets and copies inherit this mode. Explicit SIMD needs a
     * library built with OPENMP=1 and does not create worker threads.
     */
    [[nodiscard]]
    static Result<PackedStateSet> create(
        std::uint64_t ordinary_state_count, PackedSetSimd simd);

    /**
     * @brief Copies membership storage and shares universe identity.
     *
     * @note Allocates and may throw.
     */
    PackedStateSet(const PackedStateSet&) = default;

    /** @brief Transfers storage and universe identity. */
    PackedStateSet(PackedStateSet&&) noexcept = default;

    PackedStateSet& operator=(const PackedStateSet&) = delete;
    PackedStateSet& operator=(PackedStateSet&&) = delete;

    /** @brief Returns the maximum ordinary state identifier. */
    [[nodiscard]]
    std::uint64_t ordinary_state_count() const noexcept {
        return universe_->ordinary_state_count;
    }

    /** @brief Tests whether two sets share a universe identity. */
    [[nodiscard]]
    bool compatible_with(const PackedStateSet& other) const noexcept {
        return universe_.get() == other.universe_.get();
    }

    /**
     * @brief Creates an empty set sharing this universe identity.
     *
     * @note Allocates fresh membership storage.
     */
    [[nodiscard]]
    Result<PackedStateSet> make_empty() const;

    /**
     * @brief Returns exact membership of a state.
     *
     * @return Membership or ErrorCode::invalid_identifier when
     *         state exceeds ordinary_state_count().
     *
     * @note Constant-time and allocation-free on success.
     */
    [[nodiscard]]
    Result<bool> contains(StateId state) const;

    /**
     * @brief Reports whether no state belongs to this set.
     *
     * @note Scans words until a nonzero word is found.
     * @note Does not allocate.
     */
    [[nodiscard]]
    Result<bool> is_empty() const;

    /**
     * @brief Compares exact membership of compatible sets.
     *
     * @return Equality or ErrorCode::incompatible_configuration.
     *
     * @note Does not allocate on success.
     */
    [[nodiscard]]
    Result<bool> equals(const PackedStateSet& other) const;

    /**
     * @brief Sets or clears one state's membership.
     *
     * @return Success or ErrorCode::invalid_identifier.
     *
     * @note Leaves the set unchanged on validation failure.
     * @note Constant-time and allocation-free on success.
     */
    [[nodiscard]]
    Result<void> set(StateId state, bool present = true);

    /** @brief Removes every state without releasing storage. */
    void clear() noexcept;

    /**
     * @brief Includes every valid state, including outside_state.
     *
     * @note Unused high bits remain zero.
     * @note Does not allocate.
     */
    void fill() noexcept;

    /**
     * @brief Replaces membership with that of a compatible set.
     *
     * @return Success or ErrorCode::incompatible_configuration.
     *
     * @note Self-assignment is supported.
     * @note Does not allocate on success.
     */
    [[nodiscard]]
    Result<void> assign(const PackedStateSet& other);

    /**
     * @brief Replaces this set by a union b.
     *
     * @note Destination may alias either or both operands.
     * @note All sets must share a universe identity.
     * @note Does not allocate on success.
     */
    [[nodiscard]]
    Result<void> assign_union(
        const PackedStateSet& a,
        const PackedStateSet& b);

    /**
     * @brief Replaces this set by a intersection b.
     *
     * @note Destination may alias either or both operands.
     * @note All sets must share a universe identity.
     * @note Does not allocate on success.
     */
    [[nodiscard]]
    Result<void> assign_intersection(
        const PackedStateSet& a,
        const PackedStateSet& b);

    /**
     * @brief Replaces this set by a minus b.
     *
     * @note Destination may alias either or both operands.
     * @note All sets must share a universe identity.
     * @note Does not allocate on success.
     */
    [[nodiscard]]
    Result<void> assign_difference(
        const PackedStateSet& a,
        const PackedStateSet& b);

    /**
     * @brief Exposes read-only packed membership storage.
     *
     * @return Contiguous words, ordered by increasing state identifier.
     *
     * @note This is a backend-specific extension, not part of StateSet.
     * @note The view does not extend storage lifetime.
     * @note Mutations change values visible through this view.
     * @note No alignment beyond Word's required alignment is promised.
     */
    [[nodiscard]]
    std::span<const Word> words() const noexcept {
        return {words_.data(), words_.size()};
    }

private:
    friend struct detail::PackedStateSetWordWriter;

    /** @brief Immutable metadata whose identity defines compatibility. */
    struct Universe {
        std::uint64_t ordinary_state_count;
        bool use_simd;
    };

    PackedStateSet(
        std::shared_ptr<const Universe> universe,
        std::vector<Word> words) noexcept;

    /** @brief Clears unused high bits in the final word. */
    void mask_unused_bits() noexcept;

    std::shared_ptr<const Universe> universe_;
    std::vector<Word> words_;
};

static_assert(StateSet<PackedStateSet>);

} // namespace symbolic