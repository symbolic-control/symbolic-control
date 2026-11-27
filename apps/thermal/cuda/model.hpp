#pragma once

#include "predecessor.hpp"
#include "../../../models/thermal/ring.hpp"
#include <array>
#include <cfenv>
#include <stdexcept>

namespace symbolic::thermal::gpu {

// The thermal grid is homogeneous. Ten one-dimensional cell_bounds queries
// reproduce the framework's outward-rounded input corners on every axis.
inline Grid make_grid(std::size_t rooms) {
    static_assert(cells_per_room == 10 && heater_levels.size() == 3);
    if (rooms < minimum_rooms || rooms > max_rooms)
        throw std::invalid_argument("CUDA thermal grid requires 3 through 19 rooms");
    if (std::fegetround() != FE_TONEAREST ||
        symbolic::detail::rounding_configuration().second != 0 || !has_gradual_underflow())
        throw std::runtime_error("CUDA comparison requires nearest rounding and gradual underflow");
    Grid g{};
    g.rooms = static_cast<int>(rooms);
    g.minimum = minimum_temperature;
    g.maximum = maximum_temperature;
    g.neighbour_gain = neighbour_gain;
    g.coefficient_scale = coefficient_scale;
    g.states = g.command_count = 1;
    for (int i = 0; i < g.rooms; ++i) {
        g.stride[i] = g.states;
        g.states *= 10;
        g.command_count *= 3;
    }
    auto axis = UniformGrid::create(std::array{temperature_axis});
    if (!axis) throw std::runtime_error(axis.error().message);
    for (unsigned i = 0; i < 10; ++i) {
        auto ok = axis.value().cell_bounds({1u + i}, {
            std::span<Real>(&g.cell_lower[i], 1), std::span<Real>(&g.cell_upper[i], 1)});
        if (!ok) throw std::runtime_error(ok.error().message);
    }
    for (unsigned h = 0; h < 3; ++h) {
        auto coefficients = room_coefficients(h);
        g.own_gain[h] = coefficients.own_gain;
        g.offset[h] = coefficients.offset;
    }
    return g;
}
} // namespace symbolic::thermal::gpu
