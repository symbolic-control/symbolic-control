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
        PackedStateSet& domain, const PackedStateSet& additions) noexcept;

    struct LayerProgress {
        bool added;
        bool remaining;
    };

    // The sets are distinct and compatible, and layer is a subset of candidates.
    static LayerProgress consume_layer(
        PackedStateSet& domain, PackedStateSet& candidates, const PackedStateSet& layer) noexcept;

    // Distinct sets. The source excludes state zero and the shifted source
    // universe fits in the destination.
    static void add_shifted(
        PackedStateSet& destination, const PackedStateSet& source, std::uint64_t offset) noexcept;
};

} // namespace symbolic::detail
