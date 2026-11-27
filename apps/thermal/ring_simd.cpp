#include "../../models/thermal/ring.hpp"

#include <bit>
#include <cstdint>
#include <limits>

namespace symbolic::thermal {
namespace {

using RealPair = Real __attribute__((vector_size(16)));
using WordPair = std::uint64_t __attribute__((vector_size(16)));

static_assert(std::bit_cast<std::uint64_t>(Real{1}) == 0x3ff0000000000000ULL);
static_assert(room_coefficients(heater_levels.size() - 1).own_gain > 0);

[[nodiscard]] RealPair step_outward(RealPair values) noexcept
{
    constexpr WordPair steps{std::numeric_limits<std::uint64_t>::max(), 1};
    return std::bit_cast<RealPair>(std::bit_cast<WordPair>(values) + steps);
}

[[nodiscard]] std::array<Real, 2> enclose_room(
    Real left, Real own, Real right, RoomCoefficients coefficients) noexcept
{
    const auto [own_gain, offset] = coefficients;
    // On the comfort box, all results stepped here are positive normal
    // binary64 values. The neighbour sum is at least 34, the own term is
    // at least 17, and the smallest offset is -45. The largest numerator
    // is below 24000. Move the low lane down and the high lane up after
    // each operation, in the same order as the scalar evaluator.
    const Real sum = left + right;
    const auto neighbour_sum = step_outward(RealPair{sum, sum});
    const auto neighbours = step_outward(neighbour_sum * Real{neighbour_gain});
    const auto retained = step_outward(RealPair{own, own} * static_cast<Real>(own_gain));
    const auto combined = step_outward(neighbours + retained);
    const auto numerator = step_outward(combined + static_cast<Real>(offset));
    const auto bounds = step_outward(numerator / Real{coefficient_scale});
    return {bounds[0], bounds[1]};
}

} // namespace

bool enclose_ring_point_simd(
    ConstVectorView state, ConstVectorView command, MutableBoxView output) noexcept
{
    return detail::enclose_ring_point(state, command, output, enclose_room);
}

} // namespace symbolic::thermal
