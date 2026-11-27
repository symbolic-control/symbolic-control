/**
 * @file ring.hpp
 * @brief Fixed competition model for a homogeneous ring of rooms.
 */

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>

#include <symbolic/core/certified_numerics.hpp>
#include <symbolic/models/certified_dynamics.hpp>
#include <symbolic/discretization/uniform_grid.hpp>

namespace symbolic::thermal {

inline constexpr int minimum_rooms = 3;
inline constexpr int minimum_temperature = 17;
inline constexpr int maximum_temperature = 22;
inline constexpr int cells_per_room = 10;
inline constexpr int cell_units_per_degree = 2;
inline constexpr GridAxis temperature_axis{
    minimum_temperature, maximum_temperature, cells_per_room
};
static_assert((maximum_temperature - minimum_temperature) * cell_units_per_degree ==
              cells_per_room);

inline constexpr int coefficient_scale = 1000;
inline constexpr int neighbour_gain = 450;
inline constexpr int exterior_gain = 45;
inline constexpr int heater_gain = 90;
inline constexpr int exterior_temperature = -1;
inline constexpr int heater_temperature = 50;
inline constexpr int heater_scale = 10;
inline constexpr std::array heater_numerators{0, 3, 6};
inline constexpr std::array heater_levels{
    Real{heater_numerators[0]} / heater_scale,
    Real{heater_numerators[1]} / heater_scale,
    Real{heater_numerators[2]} / heater_scale
};

struct RoomCoefficients {
    int own_gain;
    int offset;
};

// The command digit denotes the exact decimal level even when the Real
// used to carry it to or from the framework is rounded.
[[nodiscard]]
constexpr RoomCoefficients room_coefficients(std::size_t digit) noexcept
{
    const int heat = heater_gain * heater_numerators[digit] / heater_scale;
    return {
        coefficient_scale - 2 * neighbour_gain - exterior_gain - heat,
        exterior_gain * exterior_temperature + heat * heater_temperature
    };
}

static_assert(heater_gain % heater_scale == 0);
static_assert(room_coefficients(heater_levels.size() - 1).own_gain >= 0);

namespace detail {

template<class RoomEnclosure>
[[nodiscard]] bool enclose_ring_point(ConstVectorView state, ConstVectorView command,
                                      MutableBoxView output, RoomEnclosure enclose_room) noexcept
{
    for (std::size_t i = 0; i < state.size(); ++i) {
        const auto level = std::ranges::find(heater_levels, command[i]);
        if (level == heater_levels.end()) {
            return false;
        }
        const Real left = state[i == 0 ? state.size() - 1 : i - 1];
        const Real right = state[i + 1 == state.size() ? 0 : i + 1];
        const auto [lower, upper] = enclose_room(
            left, state[i], right, room_coefficients(level - heater_levels.begin()));
        output.lower[i] = lower;
        output.upper[i] = upper;
    }
    return true;
}

[[nodiscard]] inline std::array<Real, 2> enclose_room_scalar(
    Real left, Real own, Real right, RoomCoefficients coefficients) noexcept
{
    const auto [own_gain, offset] = coefficients;
    return {
        div_down(add_down(
            add_down(mul_down(neighbour_gain, add_down(left, right)), mul_down(own_gain, own)),
            offset), coefficient_scale),
        div_up(add_up(
            add_up(mul_up(neighbour_gain, add_up(left, right)), mul_up(own_gain, own)),
            offset), coefficient_scale)
    };
}

} // namespace detail

/** @brief Encloses a validated ring point using two hardware vector lanes. */
[[nodiscard]] bool enclose_ring_point_simd(
    ConstVectorView state, ConstVectorView command, MutableBoxView output) noexcept;

/**
 * @brief Certifies one step of the ring dynamics from a point observation.
 *
 * The supported domain is the closed comfort box and the three heater
 * levels per room. The exterior temperature is fixed.
 *
 * @pre The model has at least three rooms. The two output spans are disjoint
 *      and do not overlap the inputs. The certified arithmetic assumptions
 *      apply.
 */
class RingDynamics {
public:
    struct Workspace {};

    // The kernel receives dimension-checked temperatures in the comfort box.
    // It returns false when any heater level is invalid.
    using PointKernel = bool (*)(ConstVectorView, ConstVectorView, MutableBoxView) noexcept;

    explicit RingDynamics(std::size_t rooms, PointKernel kernel = nullptr) noexcept
        : rooms_(rooms), kernel_(kernel) {}

    [[nodiscard]] std::size_t state_dimension() const noexcept { return rooms_; }
    [[nodiscard]] std::size_t command_dimension() const noexcept { return rooms_; }
    [[nodiscard]] std::size_t disturbance_dimension() const noexcept { return 0; }

    [[nodiscard]]
    Result<Workspace> make_workspace() const {
        return Result<Workspace>::success({});
    }

    [[nodiscard]]
    Result<void> evaluate_enclosed(
        ConstVectorView state, ConstVectorView command, ConstVectorView disturbance,
        MutableBoxView output, Workspace&) const
    {
        constexpr auto operation = "RingDynamics::evaluate_enclosed";
        if (state.size() != rooms_ || command.size() != rooms_ || !disturbance.empty() ||
            output.lower.size() != rooms_ || output.upper.size() != rooms_) {
            return Result<void>::failure({
                ErrorCode::dimension_mismatch, operation, "Wrong thermal vector dimensions."
            });
        }
        if (rooms_ < minimum_rooms || !std::ranges::all_of(state, [](Real temperature) {
                return minimum_temperature <= temperature && temperature <= maximum_temperature;
            })) {
            return Result<void>::failure({
                ErrorCode::invalid_argument, operation, "State is outside the thermal model domain."
            });
        }

        const bool valid = kernel_ ? kernel_(state, command, output)
            : detail::enclose_ring_point(state, command, output, detail::enclose_room_scalar);
        if (!valid) {
            return Result<void>::failure({
                ErrorCode::invalid_argument, operation, "Unknown thermal heater level."
            });
        }
        return Result<void>::success();
    }

private:
    std::size_t rooms_;
    PointKernel kernel_;
};

static_assert(CertifiedDynamicsEvaluator<RingDynamics>);

} // namespace symbolic::thermal
