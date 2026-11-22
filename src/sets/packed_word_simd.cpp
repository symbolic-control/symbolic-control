#if defined(_OPENMP)
#include "packed_word_simd.hpp"

#include <cstddef>

namespace symbolic::detail {

using Word = PackedStateSet::Word;

void combine_simd(
    std::span<Word> output, std::span<const Word> left, std::span<const Word> right,
    SetOperation operation) noexcept
{
    // Full aliasing is safe. Each lane reads and writes the same word index.
    const auto combine = [&](auto apply) noexcept {
        #pragma omp simd
        for (std::size_t i = 0; i < output.size(); ++i) {
            output[i] = apply(left[i], right[i]);
        }
    };

    switch (operation) {
    case SetOperation::unite:
        combine([](Word a, Word b) { return a | b; });
        break;
    case SetOperation::intersect:
        combine([](Word a, Word b) { return a & b; });
        break;
    case SetOperation::subtract:
        combine([](Word a, Word b) { return a & ~b; });
        break;
    }
}

bool unite_and_check_growth_simd(
    std::span<Word> domain, std::span<const Word> additions) noexcept
{
    Word growth = 0;
    #pragma omp simd reduction(|: growth)
    for (std::size_t i = 0; i < domain.size(); ++i) {
        const Word current = domain[i];
        const Word added = additions[i];
        growth |= added & ~current;
        domain[i] = current | added;
    }
    return growth != 0;
}

PackedStateSetWordWriter::LayerProgress consume_layer_simd(
    std::span<Word> domain, std::span<Word> candidates, std::span<const Word> layer) noexcept
{
    Word added = 0;
    Word remaining = 0;
    #pragma omp simd reduction(|: added, remaining)
    for (std::size_t i = 0; i < domain.size(); ++i) {
        const Word gain = layer[i];
        const Word candidates_left = candidates[i] & ~gain;
        domain[i] |= gain;
        candidates[i] = candidates_left;
        added |= gain;
        remaining |= candidates_left;
    }
    return {added != 0, remaining != 0};
}

void add_shifted_simd(Word* output, std::span<const Word> input, unsigned shift) noexcept
{
    const auto size = input.size();
    if (shift == 0) {
        #pragma omp simd
        for (std::size_t i = 0; i < size; ++i) {
            output[i] |= input[i];
        }
        return;
    }

    output[0] |= input[0] << shift;
    // Adjacent source words replace the loop-carried shift.
    #pragma omp simd
    for (std::size_t i = 1; i < size; ++i) {
        output[i] |= (input[i] << shift) | (input[i - 1] >> (64u - shift));
    }
    const Word carry = input.back() >> (64u - shift);
    // A nonzero carry comes from valid bits, so the next word exists.
    if (carry != 0) {
        output[size] |= carry;
    }
}

} // namespace symbolic::detail
#endif
