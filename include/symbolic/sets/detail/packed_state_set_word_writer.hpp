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
