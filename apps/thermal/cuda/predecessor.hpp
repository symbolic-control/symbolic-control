#pragma once

#include <cmath>
#include <cstdint>

#if defined(__CUDACC__)
#define THERMAL_HD __host__ __device__
#else
#define THERMAL_HD
#endif

namespace symbolic::thermal::gpu {

// The flat thermal CLI uses at most 19 decimal digits in a 64-bit state ID.
constexpr int max_rooms = 19;
struct Grid {
    int rooms;
    unsigned command_count;
    std::uint64_t states;
    std::uint64_t stride[max_rooms];
    double cell_lower[10], cell_upper[10];
    double own_gain[3], offset[3];
    double neighbour_gain, coefficient_scale;
    double minimum, maximum;
};

struct Range { unsigned char first, last; };

// Every operand passed here is positive and normal on the supported grid.
// Moving one binary64 encoding implements the CPU evaluator's outward step.
template<bool Up>
THERMAL_HD inline double outward(double x) {
#ifdef __CUDA_ARCH__
    return __longlong_as_double(__double_as_longlong(x) + (Up ? 1 : -1));
#else
    return std::nextafter(x, Up ? INFINITY : -INFINITY);
#endif
}

template<bool Up>
THERMAL_HD inline double corner(const Grid& g, int left, int own, int right, int h) {
    const double* point = Up ? g.cell_upper : g.cell_lower;
    const double neighbours = outward<Up>(point[left] + point[right]);
    const double heat = outward<Up>(g.neighbour_gain * neighbours);
    const double retained = outward<Up>(g.own_gain[h] * point[own]);
    const double combined = outward<Up>(heat + retained);
    return outward<Up>(outward<Up>(combined + g.offset[h]) / g.coefficient_scale);
}

// Corresponds to BoxSuccessorMapper for a nonperiodic, ten-cell thermal
// axis, after excluding an exit. Boundary contact includes both cells.
template<bool Up>
THERMAL_HD inline double cell_position(const Grid& g, double temperature) {
    const double distance = outward<Up>(temperature - g.minimum);
    return outward<Up>(outward<Up>(distance * 10.0) / outward<!Up>(g.maximum - g.minimum));
}

THERMAL_HD inline bool ordinary_range(const Grid& g, int left, int own, int right,
                                      int heater, Range& out) {
    const double lo = corner<false>(g, left, own, right, heater);
    const double hi = corner<true>(g, left, own, right, heater);
    if (lo < g.minimum || hi > g.maximum) return false;
    const int first = lo == g.minimum ? 0 : static_cast<int>(::ceil(cell_position<false>(g, lo))) - 1;
    const int last = hi == g.maximum ? 9 : static_cast<int>(cell_position<true>(g, hi));
    out.first = static_cast<unsigned char>(first < 0 ? 0 : first);
    out.last = static_cast<unsigned char>(last > 9 ? 9 : last);
    return true;
}

// Consecutive first-axis IDs span at most ten cells and two 32-bit words.
THERMAL_HD inline bool contains_run(const std::uint32_t* target, std::uint64_t id, unsigned length) {
    const unsigned shift = static_cast<unsigned>(id % 32);
    const unsigned mask = (1u << length) - 1u;
    unsigned bits = target[id / 32] >> shift;
    if (shift + length > 32) bits |= target[id / 32 + 1] << (32 - shift);
    return (bits & mask) == mask;
}

THERMAL_HD inline bool accepts(const Grid& g, const unsigned char* cells, unsigned command,
                               const std::uint32_t* target) {
    Range ranges[max_rooms];
    unsigned char position[max_rooms];
    std::uint64_t id = 1; // zero is the outside state
    for (int i = 0; i < g.rooms; ++i) {
        const int left = cells[i == 0 ? g.rooms - 1 : i - 1];
        const int right = cells[i + 1 == g.rooms ? 0 : i + 1];
        if (!ordinary_range(g, left, cells[i], right, command % 3, ranges[i])) return false;
        command /= 3;
        position[i] = ranges[i].first;
        id += g.stride[i] * position[i];
    }
    const unsigned length = ranges[0].last - ranges[0].first + 1;
    for (;;) {
        if (!contains_run(target, id, length)) return false;
        int axis = 1;
        while (axis < g.rooms && position[axis] == ranges[axis].last) {
            id -= g.stride[axis] * (position[axis] - ranges[axis].first);
            position[axis] = ranges[axis].first;
            ++axis;
        }
        if (axis == g.rooms) return true;
        ++position[axis];
        id += g.stride[axis];
    }
}

THERMAL_HD inline unsigned first_command(const Grid& g, std::uint64_t state,
                                         const std::uint32_t* target) {
    if (state == 0 || !contains_run(target, state, 1)) return 0;
    unsigned char cells[max_rooms];
    auto digits = state - 1;
    for (int i = 0; i < g.rooms; ++i) {
        cells[i] = static_cast<unsigned char>(digits % 10);
        digits /= 10;
    }
    for (unsigned command = 0; command < g.command_count; ++command) {
        if (accepts(g, cells, command, target)) return command + 1;
    }
    return 0;
}

} // namespace symbolic::thermal::gpu

#undef THERMAL_HD
