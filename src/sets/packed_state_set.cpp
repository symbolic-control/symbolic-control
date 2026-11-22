#include <symbolic/sets/packed_state_set.hpp>

#include <algorithm>
#include <cstddef>
#include <limits>
#include <memory>
#include <new>
#include <stdexcept>
#include <utility>
#include <vector>

#include <symbolic/execution/openmp.hpp>
#include <symbolic/sets/detail/packed_state_set_word_writer.hpp>

#if defined(_OPENMP)
#include "packed_word_simd.hpp"
#endif

namespace symbolic {

namespace {

using Word = PackedStateSet::Word;

#if defined(__GNUC__) || defined(__clang__)
#define SYMBOLIC_RESTRICT __restrict__
#else
#define SYMBOLIC_RESTRICT
#endif

template<class Combine>
void combine_disjoint_words(
    Word* SYMBOLIC_RESTRICT output,
    const Word* left,
    const Word* right,
    std::size_t size,
    Combine combine) noexcept
{
    for (std::size_t i = 0; i < size; ++i) {
        output[i] = combine(left[i], right[i]);
    }
}

template<class Combine>
void combine_in_place_words(
    Word* SYMBOLIC_RESTRICT output,
    const Word* other,
    std::size_t size,
    Combine combine) noexcept
{
    for (std::size_t i = 0; i < size; ++i) {
        output[i] = combine(output[i], other[i]);
    }
}

#undef SYMBOLIC_RESTRICT

template<class Combine>
void combine_words(
    Word* output, const Word* left, const Word* right, std::size_t size,
    Combine combine) noexcept
{
    // Each set owns its buffer. Overlapping buffers therefore have equal bases.
    if (output == left && output == right) {
        for (std::size_t i = 0; i < size; ++i) {
            output[i] = combine(output[i], output[i]);
        }
    } else if (output == left) {
        combine_in_place_words(output, right, size, combine);
    } else if (output == right) {
        combine_in_place_words(output, left, size, [combine](Word current, Word other) {
            return combine(other, current);
        });
    } else {
        combine_disjoint_words(output, left, right, size, combine);
    }
}

} // namespace

PackedStateSet::PackedStateSet(
    std::shared_ptr<const Universe> universe,
    std::vector<Word> words) noexcept
    : universe_(std::move(universe)),
      words_(std::move(words))
{
}

Result<PackedStateSet> PackedStateSet::create(
    std::uint64_t ordinary_state_count)
{
    return create(ordinary_state_count, PackedSetSimd::off);
}

Result<PackedStateSet> PackedStateSet::create(
    std::uint64_t ordinary_state_count, PackedSetSimd simd)
{
    if (simd != PackedSetSimd::off && simd != PackedSetSimd::openmp) {
        return Result<PackedStateSet>::failure({
            ErrorCode::invalid_argument, "PackedStateSet::create", "Unknown packed-set SIMD mode."
        });
    }
    if (simd == PackedSetSimd::openmp && !openmp_available()) {
        return Result<PackedStateSet>::failure({
            ErrorCode::unsupported_configuration, "PackedStateSet::create",
            "Build with OPENMP=1 to use explicit packed-set SIMD."
        });
    }

    // States are numbered from 0 to ordinary_state_count inclusive.
    //
    // Example:
    // ordinary_state_count = 64
    // states = 0 ... 64
    // therefore we need two 64-bit words.
    const std::uint64_t word_count_u64 =
        ordinary_state_count / 64u + 1u; 

    // Check that the number of words can be represented by size_t.
    if (word_count_u64 >
        static_cast<std::uint64_t>(
            std::numeric_limits<std::size_t>::max())) {

        return Result<PackedStateSet>::failure(Error{
            ErrorCode::arithmetic_overflow,
            "PackedStateSet::create",
            "The packed-state-set storage size is not representable."
        });
    }

    const auto word_count =
        static_cast<std::size_t>(word_count_u64);

    // Check the capacity supported by std::vector.
    const std::vector<Word> probe;

    if (word_count > probe.max_size()) {
        return Result<PackedStateSet>::failure(Error{
            ErrorCode::resource_exhausted,
            "PackedStateSet::create",
            "The requested packed-state-set storage exceeds vector capacity."
        });
    }

    try {
        auto universe =
            std::make_shared<Universe>(
                Universe{ordinary_state_count, simd == PackedSetSimd::openmp});

        std::vector<Word> words(
            word_count,
            Word{0});

        return Result<PackedStateSet>::success(
            PackedStateSet(
                std::move(universe),
                std::move(words)));
    }
    catch (const std::bad_alloc&) {
        return Result<PackedStateSet>::failure(Error{
            ErrorCode::resource_exhausted,
            "PackedStateSet::create",
            "Unable to allocate packed-state-set storage."
        });
    }
    catch (const std::length_error&) {
        return Result<PackedStateSet>::failure(Error{
            ErrorCode::resource_exhausted,
            "PackedStateSet::create",
            "Requested packed-state-set storage exceeds container limits."
        });
    }
}

Result<PackedStateSet> PackedStateSet::make_empty() const
{
    try {
        std::vector<Word> words(
            words_.size(),
            Word{0});

        return Result<PackedStateSet>::success(
            PackedStateSet(
                universe_,
                std::move(words)));
    }
    catch (const std::bad_alloc&) {
        return Result<PackedStateSet>::failure(Error{
            ErrorCode::resource_exhausted,
            "PackedStateSet::make_empty",
            "Unable to allocate membership storage."
        });
    }
    catch (const std::length_error&) {
        return Result<PackedStateSet>::failure(Error{
            ErrorCode::resource_exhausted,
            "PackedStateSet::make_empty",
            "Requested membership storage exceeds container limits."
        });
    }
}

Result<bool> PackedStateSet::contains(
    StateId state) const
{
    if (state.value > ordinary_state_count()) {
        return Result<bool>::failure(Error{
            ErrorCode::invalid_identifier,
            "PackedStateSet::contains",
            "State identifier exceeds ordinary_state_count()."
        });
    }

    const auto word_index =
        static_cast<std::size_t>(
            state.value / 64u);

    const auto bit_index =
        static_cast<unsigned>(
            state.value % 64u);

    const Word mask =
        Word{1} << bit_index;

    return Result<bool>::success(
        (words_[word_index] & mask) != 0);
}

Result<bool> PackedStateSet::is_empty() const
{
    const bool empty =
        std::all_of(
            words_.begin(),
            words_.end(),
            [](Word word) {
                return word == Word{0};
            });

    return Result<bool>::success(empty);
}

Result<bool> PackedStateSet::equals(
    const PackedStateSet& other) const
{
    if (!compatible_with(other)) {
        return Result<bool>::failure(Error{
            ErrorCode::incompatible_configuration,
            "PackedStateSet::equals",
            "The sets do not share the same universe identity."
        });
    }

    return Result<bool>::success(
        words_ == other.words_);
}

Result<void> PackedStateSet::set(
    StateId state,
    bool present)
{
    if (state.value > ordinary_state_count()) {
        return Result<void>::failure(Error{
            ErrorCode::invalid_identifier,
            "PackedStateSet::set",
            "State identifier exceeds ordinary_state_count()."
        });
    }

    const auto word_index =
        static_cast<std::size_t>(
            state.value / 64u);

    const auto bit_index =
        static_cast<unsigned>(
            state.value % 64u);

    const Word mask =
        Word{1} << bit_index;

    if (present) {
        words_[word_index] |= mask;
    }
    else {
        words_[word_index] &= ~mask;
    }

    return Result<void>::success();
}

void PackedStateSet::clear() noexcept
{
    std::fill(
        words_.begin(),
        words_.end(),
        Word{0});
}

void PackedStateSet::fill() noexcept
{
    std::fill(
        words_.begin(),
        words_.end(),
        ~Word{0});

    mask_unused_bits();
}

Result<void> PackedStateSet::assign(
    const PackedStateSet& other)
{
    if (!compatible_with(other)) {
        return Result<void>::failure(Error{
            ErrorCode::incompatible_configuration,
            "PackedStateSet::assign",
            "The sets do not share the same universe identity."
        });
    }

    if (this != &other) {
    std::copy(
        other.words_.begin(),
        other.words_.end(),
        words_.begin());
    }
    return Result<void>::success();
}

Result<void> PackedStateSet::assign_union(
    const PackedStateSet& a,
    const PackedStateSet& b)
{
    if (!compatible_with(a)
        || !compatible_with(b)) {

        return Result<void>::failure(Error{
            ErrorCode::incompatible_configuration,
            "PackedStateSet::assign_union",
            "All sets must share the same universe identity."
        });
    }

#if defined(_OPENMP)
    if (universe_->use_simd) {
        detail::combine_simd(words_, a.words_, b.words_, detail::SetOperation::unite);
        return Result<void>::success();
    }
#endif
    combine_words(words_.data(), a.words_.data(), b.words_.data(), words_.size(),
                  [](Word left, Word right) { return left | right; });

    return Result<void>::success();
}

Result<void> PackedStateSet::assign_intersection(
    const PackedStateSet& a,
    const PackedStateSet& b)
{
    if (!compatible_with(a)
        || !compatible_with(b)) {

        return Result<void>::failure(Error{
            ErrorCode::incompatible_configuration,
            "PackedStateSet::assign_intersection",
            "All sets must share the same universe identity."
        });
    }

#if defined(_OPENMP)
    if (universe_->use_simd) {
        detail::combine_simd(words_, a.words_, b.words_, detail::SetOperation::intersect);
        return Result<void>::success();
    }
#endif
    combine_words(words_.data(), a.words_.data(), b.words_.data(), words_.size(),
                  [](Word left, Word right) { return left & right; });

    return Result<void>::success();
}

Result<void> PackedStateSet::assign_difference(
    const PackedStateSet& a,
    const PackedStateSet& b)
{
    if (!compatible_with(a)
        || !compatible_with(b)) {

        return Result<void>::failure(Error{
            ErrorCode::incompatible_configuration,
            "PackedStateSet::assign_difference",
            "All sets must share the same universe identity."
        });
    }

    // The left operand already has zero padding bits.
#if defined(_OPENMP)
    if (universe_->use_simd) {
        detail::combine_simd(words_, a.words_, b.words_, detail::SetOperation::subtract);
        return Result<void>::success();
    }
#endif
    combine_words(words_.data(), a.words_.data(), b.words_.data(), words_.size(),
                  [](Word left, Word right) { return left & ~right; });

    return Result<void>::success();
}

void PackedStateSet::mask_unused_bits() noexcept
{
    // The last valid state is ordinary_state_count().
    // Its position inside the final 64-bit word is:
    //
    // ordinary_state_count() % 64
    const auto last_valid_bit =
        static_cast<unsigned>(
            ordinary_state_count() % 64u);

    // If the last valid bit is 63,
    // every bit of the final word is valid.
    if (last_valid_bit == 63u) {
        return;
    }

    // Example:
    //
    // last_valid_bit = 4
    //
    // mask:
    // 000...00011111
    //
    // bits 0 through 4 remain,
    // everything above bit 4 is cleared.
    const Word mask =
        (Word{1} << (last_valid_bit + 1u))
        - Word{1};

    words_.back() &= mask;
}

} // namespace symbolic

namespace symbolic::detail {

// The sets share a universe. Returns whether any bit was added.
bool PackedStateSetWordWriter::unite_and_check_growth(
    PackedStateSet& domain, const PackedStateSet& additions) noexcept
{
#if defined(_OPENMP)
    if (domain.universe_->use_simd) {
        return unite_and_check_growth_simd(domain.words_, additions.words_);
    }
#endif

    PackedStateSet::Word growth = 0;
    for (std::size_t i = 0; i < domain.words_.size(); ++i) {
        const auto current = domain.words_[i];
        const auto added = additions.words_[i];
        growth |= added & ~current;
        domain.words_[i] = current | added;
    }
    return growth != 0;
}

// The sets are distinct and compatible, and layer is a subset of candidates.
PackedStateSetWordWriter::LayerProgress PackedStateSetWordWriter::consume_layer(
    PackedStateSet& domain, PackedStateSet& candidates, const PackedStateSet& layer) noexcept
{
#if defined(_OPENMP)
    if (domain.universe_->use_simd) {
        return consume_layer_simd(domain.words_, candidates.words_, layer.words_);
    }
#endif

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
void PackedStateSetWordWriter::add_shifted(
    PackedStateSet& destination, const PackedStateSet& source, std::uint64_t offset) noexcept
{
    using Word = PackedStateSet::Word;
    const auto word_offset = static_cast<std::size_t>(offset / 64u);
    const auto shift = static_cast<unsigned>(offset % 64u);
    const auto& input = source.words_;
    auto* output = destination.words_.data() + word_offset;

#if defined(_OPENMP)
    if (destination.universe_->use_simd) {
        add_shifted_simd(output, input, shift);
        return;
    }
#endif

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

} // namespace symbolic::detail
