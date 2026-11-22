#pragma once

#include <cstddef>
#include <cstdint>

#include <symbolic/sets/packed_state_set.hpp>

namespace symbolic::detail {

struct PackedStateSetWordWriter {
    // The caller constructs bits from valid states.
    static void write(PackedStateSet& set, std::size_t index, PackedStateSet::Word bits) noexcept
    {
        set.words_[index] = bits;
    }

    // The sets share a universe. Returns whether any bit was added.
    static bool unite_and_check_growth(
        PackedStateSet& domain, const PackedStateSet& additions) noexcept
    {
        PackedStateSet::Word growth = 0;
        for (std::size_t i = 0; i < domain.words_.size(); ++i) {
            const auto current = domain.words_[i];
            const auto added = additions.words_[i];
            growth |= added & ~current;
            domain.words_[i] = current | added;
        }
        return growth != 0;
    }

    struct LayerProgress {
        bool added;
        bool remaining;
    };

    // The sets are distinct and compatible, and layer is a subset of candidates.
    static LayerProgress consume_layer(
        PackedStateSet& domain, PackedStateSet& candidates, const PackedStateSet& layer) noexcept
    {
        PackedStateSet::Word added = 0;
        PackedStateSet::Word remaining = 0;
        for (std::size_t i = 0; i < domain.words_.size(); ++i) {
            const auto gain = layer.words_[i];
            const auto candidates_left = candidates.words_[i] & ~gain;
            domain.words_[i] |= gain;
            candidates.words_[i] = candidates_left;
            added |= gain;
            remaining |= candidates_left;
        }
        return {added != 0, remaining != 0};
    }

    // Distinct sets. The source excludes state zero and the shifted source
    // universe fits in the destination.
    static void add_shifted(
        PackedStateSet& destination, const PackedStateSet& source, std::uint64_t offset) noexcept
    {
        using Word = PackedStateSet::Word;
        const auto word_offset = static_cast<std::size_t>(offset / 64u);
        const auto shift = static_cast<unsigned>(offset % 64u);
        const auto& input = source.words_;
        auto* output = destination.words_.data() + word_offset;

        if (shift == 0) {
            for (std::size_t i = 0; i < input.size(); ++i) {
                output[i] |= input[i];
            }
            return;
        }

        Word carry = 0;
        for (std::size_t i = 0; i < input.size(); ++i) {
            const Word word = input[i];
            output[i] |= (word << shift) | carry;
            carry = word >> (64u - shift);
        }
        // A nonzero carry comes from valid bits, so the next word exists.
        if (carry != 0) {
            output[input.size()] |= carry;
        }
    }
};

} // namespace symbolic::detail
