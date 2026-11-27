#include "../../apps/thermal/cuda/model.hpp"
#ifdef SYMBOLIC_THERMAL_CUDA
#include "../../apps/thermal/cuda/device.hpp"
#endif
#include <algorithm>
#include <array>
#include <iostream>
#include <stdexcept>
#include <vector>
#include <symbolic/controllers/dense_policy_builder.hpp>
#include <symbolic/reachability/monotone.hpp>
#include <symbolic/synthesis/safety_controller.hpp>
#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/transitions/box_successor_cursor.hpp>

namespace {
using namespace symbolic;
using namespace symbolic::thermal;

template<class T> T checked(Result<T> result) {
    if (!result) throw std::runtime_error(result.error().message);
    return std::move(result).value();
}

void check_case(bool remove_cells) {
    const auto g = gpu::make_grid(3);
    const auto grid = checked(UniformGrid::create(std::array{temperature_axis, temperature_axis, temperature_axis}));
    const ConstVectorView levels = heater_levels;
    const auto commands = checked(CartesianCommandSet::create(std::array{levels, levels, levels}));
    const RingDynamics model(3);
    const MonotoneEnclosure enclosure(model, AssumeComponentwiseMonotone{});
    const auto relation = checked(OnDemandTransitions<decltype(enclosure)>::create(grid, commands, enclosure, {}));
    const BoxSuccessorCursor cursor(relation);
    auto safe = checked(PackedStateSet::create(g.states));
    for (std::uint64_t s = 1; s <= g.states; ++s)
        if (!remove_cells || s % 3 != 0) checked(safe.set({s}, true));

    const auto pre = checked(ExplicitPredecessor<decltype(cursor)>::create(cursor, safe));
    const auto policy = checked(synthesize_safety_controller(pre, safe,
        checked(DensePolicyBuilder::create(safe, commands.command_count())), SafetyWitnessStorage::reuse_builder));
    // Independent comparison of every joint transition's containment in a full
    // and a perforated target, including commands skipped by early acceptance.
    auto work = checked(cursor.make_workspace());
    auto bounds_work = checked(relation.make_workspace());
    std::vector<std::uint32_t> target(g.states / 32 + 1);
    for (std::uint64_t s = 1; s <= g.states; ++s)
        if (checked(safe.contains({s}))) target[s / 32] |= 1u << (s % 32);
    for (std::uint64_t s = 1; s <= g.states; ++s) {
        std::array<CellIndex, 3> digits;
        checked(grid.decode({s}, digits));
        unsigned char cells[3];
        std::copy(digits.begin(), digits.end(), cells);
        for (unsigned u = 1; u <= g.command_count; ++u) {
            const auto box = checked(relation.successors({s}, {u}, bounds_work));
            unsigned heaters = u - 1;
            bool exits = false;
            for (unsigned i = 0; i < 3; ++i) {
                gpu::Range r{};
                if (gpu::ordinary_range(g, cells[(i + 2) % 3], cells[i], cells[(i + 1) % 3], heaters % 3, r)) {
                    const auto& axis = box.axes[i];
                    if (axis.count != 1 || axis.intervals[0].first != r.first ||
                        axis.intervals[0].last != r.last)
                        throw std::runtime_error("CUDA ordinary successor range disagrees with CPU");
                } else {
                    exits = true;
                }
                heaters /= 3;
            }
            if (exits != box.includes_outside) throw std::runtime_error("CUDA exit flag disagrees with CPU");
            checked(cursor.start({s}, {u}, work));
            bool nonempty = false, inside = true;
            while (auto successor = checked(cursor.next(work))) {
                nonempty = true;
                if (!checked(safe.contains(*successor))) { inside = false; break; }
            }
            if (gpu::accepts(g, cells, u - 1, target.data()) != (nonempty && inside))
                throw std::runtime_error("CUDA predecessor math disagrees with CPU successor traversal");
        }
    }

    std::vector<unsigned> result(g.states + 1);
    unsigned passes = 0;
    for (;;) {
        auto next = target;
        for (std::uint64_t s = 1; s <= g.states; ++s) {
            result[s] = gpu::first_command(g, s, target.data());
            if (!result[s]) next[s / 32] &= ~(1u << (s % 32));
        }
        ++passes;
        if (target == next) break;
        target.swap(next);
    }
    if (remove_cells && passes < 2) throw std::runtime_error("Expected a shrinking target");

#ifdef SYMBOLIC_THERMAL_CUDA
    std::vector<unsigned> device(result.size());
    gpu::check_capacity(g);
    const auto device_passes = gpu::solve(g, safe.words().data(),
        [](void* output, std::uint64_t state, std::uint32_t command) {
            static_cast<std::vector<unsigned>*>(output)->at(state) = command;
        }, &device);
    if (device_passes != passes || device != result)
        throw std::runtime_error("GPU policy or convergence disagrees with host calculation");
#endif
    for (std::uint64_t s = 0; s <= g.states; ++s) {
        const auto decision = checked(policy.query({s}));
        const auto* command = std::get_if<ApplyCommand>(&decision);
        if ((command ? command->command.value : 0) != result[s])
            throw std::runtime_error("CUDA predecessor produced a different winning cell or witness");
    }
    std::cout << "Three-room check passed, fixed-point passes=" << passes << '\n';
}
}

int main() {
    try { check_case(false); check_case(true); }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
