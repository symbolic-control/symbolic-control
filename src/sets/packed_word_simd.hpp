#pragma once

#include <span>

#include <symbolic/sets/detail/packed_state_set_word_writer.hpp>

namespace symbolic::detail {

enum class SetOperation { unite, intersect, subtract };

void combine_simd(
    std::span<PackedStateSet::Word> output,
    std::span<const PackedStateSet::Word> left,
    std::span<const PackedStateSet::Word> right,
    SetOperation operation) noexcept;

[[nodiscard]]
bool unite_and_check_growth_simd(
    std::span<PackedStateSet::Word> domain,
    std::span<const PackedStateSet::Word> additions) noexcept;

[[nodiscard]]
PackedStateSetWordWriter::LayerProgress consume_layer_simd(
    std::span<PackedStateSet::Word> domain,
    std::span<PackedStateSet::Word> candidates,
    std::span<const PackedStateSet::Word> layer) noexcept;

// output points at the destination word covering the first input bit.
void add_shifted_simd(
    PackedStateSet::Word* output,
    std::span<const PackedStateSet::Word> input,
    unsigned shift) noexcept;

} // namespace symbolic::detail
