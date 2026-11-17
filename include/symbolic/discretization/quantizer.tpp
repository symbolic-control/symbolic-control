#include <array>
#include <bit>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>

#include <symbolic/core/certified_numerics.hpp>

namespace symbolic {
namespace detail {

static_assert(
    sizeof(Real) == sizeof(std::uint64_t) &&
    std::numeric_limits<Real>::radix == 2 &&
    std::numeric_limits<Real>::digits == 53 &&
    std::numeric_limits<Real>::min_exponent == -1021 &&
    std::numeric_limits<Real>::max_exponent == 1024 &&
    std::bit_cast<std::uint64_t>(Real{1}) == 0x3ff0000000000000ULL,
    "Exact grid quantization requires IEEE 754 binary64 Real.");

// Binary64 coordinates are integers in units of 2^-1074. A distance
// needs at most 2099 bits, and scaling by a CellIndex adds up to 32 bits.
class GridInteger {
public:
    static GridInteger magnitude(Real value) noexcept
    {
        const auto bits = std::bit_cast<std::uint64_t>(value);
        const auto exponent = static_cast<unsigned>((bits >> 52) & 0x7ffu);
        auto significand = bits & fraction_mask;
        if (exponent != 0) {
            significand |= std::uint64_t{1} << 52;
        }

        GridInteger result;
        result.words_[0] = static_cast<std::uint32_t>(significand);
        result.words_[1] = static_cast<std::uint32_t>(significand >> word_bits);
        return result.shift_left(exponent == 0 ? 0 : exponent - 1);
    }

    unsigned bit_width() const noexcept
    {
        for (std::size_t i = words_.size(); i != 0; --i) {
            if (words_[i - 1] != 0) {
                return static_cast<unsigned>(i - 1) * word_bits +
                    static_cast<unsigned>(std::bit_width(words_[i - 1]));
            }
        }
        return 0;
    }

    bool operator==(const GridInteger&) const noexcept = default;

    std::strong_ordering operator<=>(const GridInteger& other) const noexcept
    {
        for (std::size_t i = words_.size(); i != 0; --i) {
            if (const auto order = words_[i - 1] <=> other.words_[i - 1]; order != 0) {
                return order;
            }
        }
        return std::strong_ordering::equal;
    }

    GridInteger operator+(const GridInteger& other) const noexcept
    {
        GridInteger result;
        std::uint64_t carry = 0;
        for (std::size_t i = 0; i < words_.size(); ++i) {
            const auto sum = std::uint64_t{words_[i]} + other.words_[i] + carry;
            result.words_[i] = static_cast<std::uint32_t>(sum);
            carry = sum >> word_bits;
        }
        return result;
    }

    // The caller has established that this value is at least other.
    GridInteger operator-(const GridInteger& other) const noexcept
    {
        GridInteger result;
        std::uint64_t borrow = 0;
        for (std::size_t i = 0; i < words_.size(); ++i) {
            const auto minuend = std::uint64_t{words_[i]};
            const auto subtrahend = std::uint64_t{other.words_[i]} + borrow;
            result.words_[i] = static_cast<std::uint32_t>(minuend - subtrahend);
            borrow = minuend < subtrahend;
        }
        return result;
    }

    GridInteger scaled(std::uint32_t factor) const noexcept
    {
        GridInteger result;
        std::uint64_t carry = 0;
        for (std::size_t i = 0; i < words_.size(); ++i) {
            const auto product = std::uint64_t{words_[i]} * factor + carry;
            result.words_[i] = static_cast<std::uint32_t>(product);
            carry = product >> word_bits;
        }
        return result;
    }

    GridInteger remainder(const GridInteger& modulus) const noexcept
    {
        if (*this < modulus) {
            return *this;
        }

        GridInteger remaining = *this;
        unsigned shift = bit_width() - modulus.bit_width();
        // Align the leading bits, then perform binary long division.
        GridInteger divisor = modulus.shift_left(shift);
        for (;;) {
            if (remaining >= divisor) {
                remaining = remaining - divisor;
            }
            if (shift == 0 || remaining < modulus) {
                return remaining;
            }
            divisor.shift_right_one();
            --shift;
        }
    }

    std::optional<Real> as_real(bool negative) const noexcept
    {
        const unsigned width = bit_width();
        const unsigned shift = width > 53 ? width - 53 : 0;
        if (has_bits_below(shift)) {
            return std::nullopt;
        }

        std::uint64_t significand = 0;
        for (unsigned i = width; i > shift; --i) {
            const unsigned bit = i - 1;
            significand = (significand << 1) |
                ((words_[bit / word_bits] >> (bit % word_bits)) & 1u);
        }
        const std::uint64_t exponent = width < 53 ? 0 : shift + 1;
        const std::uint64_t sign = std::uint64_t{negative} << 63;
        return std::bit_cast<Real>(sign | (exponent << 52) | (significand & fraction_mask));
    }

private:
    static constexpr unsigned word_bits = 32;
    static constexpr std::uint64_t fraction_mask = (std::uint64_t{1} << 52) - 1;

    GridInteger shift_left(unsigned shift) const noexcept
    {
        GridInteger result;
        const std::size_t first = shift / word_bits;
        const unsigned bit_shift = shift % word_bits;
        std::uint64_t carry = 0;
        for (std::size_t i = first; i < words_.size(); ++i) {
            const auto word = (std::uint64_t{words_[i - first]} << bit_shift) | carry;
            result.words_[i] = static_cast<std::uint32_t>(word);
            carry = word >> word_bits;
        }
        return result;
    }

    void shift_right_one() noexcept
    {
        std::uint32_t carry = 0;
        for (std::size_t i = words_.size(); i != 0; --i) {
            const auto word = words_[i - 1];
            words_[i - 1] = (word >> 1) | carry;
            carry = word << (word_bits - 1);
        }
    }

    bool has_bits_below(unsigned shift) const noexcept
    {
        const unsigned full_words = shift / word_bits;
        for (unsigned i = 0; i < full_words; ++i) {
            if (words_[i] != 0) {
                return true;
            }
        }
        const auto mask = (std::uint32_t{1} << (shift % word_bits)) - 1u;
        return (words_[full_words] & mask) != 0;
    }

    std::array<std::uint32_t, 67> words_{};
};

inline GridInteger grid_distance(Real upper, Real lower) noexcept
{
    const auto upper_magnitude = GridInteger::magnitude(upper);
    const auto lower_magnitude = GridInteger::magnitude(lower);
    if (lower >= 0) {
        return upper_magnitude - lower_magnitude;
    }
    if (upper <= 0) {
        return lower_magnitude - upper_magnitude;
    }
    return upper_magnitude + lower_magnitude;
}

inline std::optional<Real> normalize_grid_coordinate(
    const GridAxis& axis, Real coordinate) noexcept
{
    if (!axis.periodic || (coordinate >= axis.lower && coordinate < axis.upper)) {
        return coordinate;
    }
    if (coordinate == axis.upper) {
        return axis.lower;
    }

    const auto period = grid_distance(axis.upper, axis.lower);
    const bool below = coordinate < axis.lower;
    const auto distance = below ? grid_distance(axis.lower, coordinate)
                                : grid_distance(coordinate, axis.lower);
    const auto residue = distance.remainder(period);
    if (residue == GridInteger{}) {
        return axis.lower;
    }

    const auto offset = below ? period - residue : residue;
    const auto lower = GridInteger::magnitude(axis.lower);
    if (axis.lower >= 0) {
        return (lower + offset).as_real(false);
    }
    if (offset < lower) {
        return (lower - offset).as_real(true);
    }
    return (offset - lower).as_real(false);
}

struct GridAxisLocation {
    CellIndex cell;
    AxisBoundary boundary;
};

inline GridAxisLocation locate_grid_coordinate(
    const GridAxis& axis, Real coordinate) noexcept
{
    if (coordinate == axis.lower) {
        return {0, axis.periodic ? AxisBoundary::periodic_seam
                                 : AxisBoundary::nonperiodic_lower};
    }
    if (coordinate == axis.upper) {
        return {axis.subdivisions - 1, AxisBoundary::nonperiodic_upper};
    }
    if (axis.subdivisions == 1) {
        return {0, AxisBoundary::none};
    }

    const auto width = grid_distance(axis.upper, axis.lower);
    const auto position = grid_distance(coordinate, axis.lower).scaled(axis.subdivisions);
    CellIndex first = 0;
    CellIndex past = axis.subdivisions;
    // The cell starts at the greatest boundary whose scaled value is at most position.
    while (past - first > 1) {
        const CellIndex middle = first + (past - first) / 2;
        const auto boundary = width.scaled(middle);
        if (position == boundary) {
            return {middle, AxisBoundary::internal};
        }
        if (position < boundary) {
            past = middle;
        } else {
            first = middle;
        }
    }
    return {first, AxisBoundary::none};
}

inline bool incident_grid_cell(
    const GridAxis& axis, Real coordinate, AxisBoundary boundary,
    CellIndex selected) noexcept
{
    if (selected >= axis.subdivisions) {
        return false;
    }
    if (boundary == AxisBoundary::periodic_seam) {
        return selected == 0 || selected == axis.subdivisions - 1;
    }
    if (boundary == AxisBoundary::nonperiodic_lower) {
        return selected == 0;
    }
    if (boundary == AxisBoundary::nonperiodic_upper) {
        return selected == axis.subdivisions - 1;
    }

    const auto width = grid_distance(axis.upper, axis.lower);
    const auto position = grid_distance(coordinate, axis.lower).scaled(axis.subdivisions);
    return width.scaled(selected) <= position && position <= width.scaled(selected + 1);
}

} // namespace detail

template<class BoundaryPolicy>
Result<StateId> Quantizer<BoundaryPolicy>::quantize(
    ConstVectorView state,
    QuantizationWorkspace workspace) const
{
    using Quantization = Result<StateId>;
    constexpr auto operation = "Quantizer::quantize";
    const std::size_t dimension = grid_->dimension();
    if (state.size() != dimension || workspace.normalized_state.size() != dimension ||
        workspace.coordinates.size() != dimension || workspace.boundaries.size() != dimension) {
        return Quantization::failure({
            ErrorCode::dimension_mismatch, operation,
            "State and workspace sizes must match the grid dimension."
        });
    }
    if (!all_finite(state)) {
        return Quantization::failure({
            ErrorCode::invalid_argument, operation,
            "State coordinates must be finite."
        });
    }
    if (!has_gradual_underflow()) {
        return Quantization::failure({
            ErrorCode::numerical_failure, operation,
            "Quantization requires gradual floating-point underflow."
        });
    }

    const auto axes = grid_->axes();
    for (std::size_t i = 0; i < dimension; ++i) {
        const GridAxis& axis = axes[i];
        if (!axis.periodic && (state[i] < axis.lower || state[i] > axis.upper)) {
            return Quantization::success(outside_state);
        }
    }

    bool on_boundary = false;
    for (std::size_t i = 0; i < dimension; ++i) {
        const auto coordinate = detail::normalize_grid_coordinate(axes[i], state[i]);
        if (!coordinate) {
            return Quantization::failure({
                ErrorCode::numerical_failure, operation,
                "A periodic coordinate has no exact canonical Real representation."
            });
        }
        const auto location = detail::locate_grid_coordinate(axes[i], *coordinate);
        workspace.normalized_state[i] = *coordinate;
        workspace.coordinates[i] = location.cell;
        workspace.boundaries[i] = location.boundary;
        on_boundary |= location.boundary != AxisBoundary::none;
    }

    if (on_boundary) {
        auto resolved = policy_.resolve(
            *grid_, workspace.normalized_state, workspace.boundaries, workspace.coordinates);
        if (!resolved) {
            return Quantization::failure(std::move(resolved).error());
        }

        for (std::size_t i = 0; i < dimension; ++i) {
            if (!detail::incident_grid_cell(
                    axes[i], workspace.normalized_state[i],
                    workspace.boundaries[i], workspace.coordinates[i])) {
                return Quantization::failure({
                    ErrorCode::internal_invariant_violation, operation,
                    "The boundary policy selected a cell not incident to the observation."
                });
            }
        }
    }
    return grid_->encode(workspace.coordinates);
}

} // namespace symbolic
