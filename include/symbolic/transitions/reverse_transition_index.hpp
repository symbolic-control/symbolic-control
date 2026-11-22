/**
 * @file reverse_transition_index.hpp
 * @brief Shared reverse transition storage for indexed synthesis.
 */

#pragma once

#include <algorithm>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory_resource>
#include <new>
#include <span>
#include <vector>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/packed_state_set.hpp>
#include <symbolic/transitions/successor_provider.hpp>

namespace symbolic::detail {

struct WorklistDoesNotFit : std::bad_alloc {};

// Counts live allocation requests across all workers, including both
// buffers during growth.
class WorklistMemory final : public std::pmr::memory_resource {
public:
    explicit WorklistMemory(std::size_t bytes) noexcept : available_(bytes) {}

private:
    void* do_allocate(std::size_t bytes, std::size_t alignment) override {
        auto available = available_.load(std::memory_order_relaxed);
        do {
            if (bytes > available) {
                throw WorklistDoesNotFit{};
            }
        } while (!available_.compare_exchange_weak(
            available, available - bytes, std::memory_order_relaxed));

        try {
            return std::pmr::new_delete_resource()->allocate(bytes, alignment);
        } catch (...) {
            available_.fetch_add(bytes, std::memory_order_relaxed);
            throw;
        }
    }

    void do_deallocate(
        void* pointer, std::size_t bytes, std::size_t alignment) override
    {
        std::pmr::new_delete_resource()->deallocate(pointer, bytes, alignment);
        available_.fetch_add(bytes, std::memory_order_relaxed);
    }

    bool do_is_equal(const std::pmr::memory_resource& other) const noexcept override {
        return this == &other;
    }

    std::atomic_size_t available_;
};

// The caller has checked the universe and the identifier range.
inline bool contains_packed_state(
    std::span<const PackedStateSet::Word> words, std::uint64_t state) noexcept
{
    constexpr auto bits = std::numeric_limits<PackedStateSet::Word>::digits;
    const auto index = static_cast<std::size_t>(state / bits);
    return (words[index] & (PackedStateSet::Word{1} << (state % bits))) != 0;
}

// Index rows are one-based in both layouts. Compact rows map back to
// the original StateIds when querying transitions and emitting policies.
class WorklistStateMap {
public:
    WorklistStateMap(const PackedStateSet& admissible, bool compact, WorklistMemory& memory)
        : admissible_(admissible.words()),
          row_count_(admissible.ordinary_state_count()),
          compact_(compact),
          ids_(&memory)
    {
        if (!compact_) {
            return;
        }

        row_count_ = 0;
        for (const auto word : admissible_) {
            row_count_ += std::popcount(word);
        }
        if (row_count_ > ids_.max_size()) {
            throw WorklistDoesNotFit{};
        }
        ids_.reserve(static_cast<std::size_t>(row_count_));
        constexpr auto bits = std::numeric_limits<PackedStateSet::Word>::digits;
        for (std::size_t word_index = 0; word_index < admissible_.size(); ++word_index) {
            const auto base = static_cast<std::uint64_t>(word_index) * bits;
            auto word = admissible_[word_index];
            while (word != 0) {
                ids_.push_back(StateId{
                    base + static_cast<std::uint64_t>(std::countr_zero(word))
                });
                word &= word - 1;
            }
        }
    }

    [[nodiscard]]
    std::uint64_t size() const noexcept { return row_count_; }

    [[nodiscard]]
    StateId state_at(std::size_t row) const noexcept {
        return compact_ ? ids_[row - 1] : StateId{row};
    }

    [[nodiscard]]
    bool row_is_admissible(std::size_t row) const noexcept {
        return compact_ || contains_packed_state(admissible_, row);
    }

    // Returns zero when a valid symbolic state is outside admissible.
    [[nodiscard]]
    std::size_t row_of(StateId state) const noexcept {
        if (!contains_packed_state(admissible_, state.value)) {
            return 0;
        }
        if (!compact_) {
            return static_cast<std::size_t>(state.value);
        }
        const auto entry = std::ranges::lower_bound(ids_, state.value, {}, &StateId::value);
        return static_cast<std::size_t>(entry - ids_.begin()) + 1;
    }

private:
    std::span<const PackedStateSet::Word> admissible_;
    std::uint64_t row_count_;
    bool compact_;
    std::pmr::vector<StateId> ids_;
};

struct ReverseTransitionIndex {
    using Id = std::uint32_t;

    explicit ReverseTransitionIndex(WorklistMemory& memory)
        : offsets(&memory), pairs(&memory), remaining(&memory) {}

    [[nodiscard]]
    std::span<const Id> incoming(std::size_t state) const noexcept {
        const auto begin = offsets[state - 1];
        return std::span<const Id>{pairs}.subspan(begin, offsets[state] - begin);
    }

    std::pmr::vector<std::size_t> offsets;
    std::pmr::vector<Id> pairs;
    // Pair ID is (row - 1) * command_count + (command - 1).
    // Zero also denotes an empty or rejected pair, which has no indexed edges.
    std::pmr::vector<Id> remaining;
};

// Preconditions: matching universes, positive command count, and no state zero
// in admissible. An empty terminal view includes every admissible source.
// Above one worker, the provider must support concurrent queries and
// workspace creation.
// Throws WorklistDoesNotFit for the configured budget or index-width limit.
template<SuccessorProvider Transitions>
[[nodiscard]]
Result<ReverseTransitionIndex> make_reverse_transition_index(
    const Transitions& transitions,
    const WorklistStateMap& state_map,
    std::span<const PackedStateSet::Word> terminal,
    WorklistMemory& memory,
    std::size_t worker_count = 1);

} // namespace symbolic::detail

#include <symbolic/transitions/reverse_transition_index.tpp>
