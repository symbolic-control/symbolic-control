#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>

namespace symbolic::detail {

// Extract one coordinate of a zero-based mixed-radix offset.
template<class Offset>
inline Offset take_mixed_radix_digit(Offset& remaining, Offset radix) noexcept
{
    const Offset digit = remaining % radix;
    remaining /= radix;
    return digit;
}

// The offset is below the checked product of the positive radices.
// A validated Cartesian space always has at least one coordinate.
template<class ReadRadix, class WriteDigit>
inline void decode_mixed_radix(
    std::uint64_t offset, std::uint64_t count, std::size_t dimension,
    ReadRadix read_radix, WriteDigit write_digit)
{
    const auto decode = [&]<class Offset>(Offset remaining) {
        const auto last = dimension - 1;
        for (std::size_t i = 0; i < last; ++i) {
            const auto radix = static_cast<Offset>(read_radix(i));
            write_digit(i, take_mixed_radix_digit(remaining, radix));
        }
        // The remaining offset is already the most significant digit.
        write_digit(last, remaining);
    };

    if (count <= std::numeric_limits<std::uint32_t>::max()) {
        decode(static_cast<std::uint32_t>(offset));
    } else {
        decode(offset);
    }
}

} // namespace symbolic::detail
