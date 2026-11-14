#include <symbolic/sets/packed_state_set.hpp>

#include <algorithm>
#include <limits>
#include <memory>
#include <new>
#include <stdexcept>
#include <utility>
#include <vector>

namespace symbolic {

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
                Universe{ordinary_state_count});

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

    for (std::size_t i = 0;
         i < words_.size();
         ++i) {

        words_[i] =
            a.words_[i]
            | b.words_[i];
    }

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

    for (std::size_t i = 0;
         i < words_.size();
         ++i) {

        words_[i] =
            a.words_[i]
            & b.words_[i];
    }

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

    for (std::size_t i = 0;
         i < words_.size();
         ++i) {

        words_[i] =
            a.words_[i]
            & ~b.words_[i];
    }

    mask_unused_bits();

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