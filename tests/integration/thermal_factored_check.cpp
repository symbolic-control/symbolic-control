#include "../../apps/thermal/factored.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

#include <symbolic/controllers/dense_policy_builder.hpp>
#include <symbolic/controllers/state_feedback_controller.hpp>
#include <symbolic/reachability/monotone.hpp>
#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/synthesis/safety_controller.hpp>
#include <symbolic/transitions/box_successor_cursor.hpp>

namespace {

using namespace symbolic;
using namespace symbolic::thermal;

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template<class T>
T checked(Result<T> result) {
    if (!result) {
        throw std::runtime_error(result.error().operation + ": " + result.error().message);
    }
    return std::move(result).value();
}

void check_thermal_ablation() {
    constexpr std::size_t rooms = 3;
    const auto grid = checked(UniformGrid::create(std::array{
        temperature_axis, temperature_axis, temperature_axis
    }));
    const ConstVectorView levels = heater_levels;
    const auto commands = checked(CartesianCommandSet::create(std::array{levels, levels, levels}));
    const RingDynamics model(rooms);
    const MonotoneEnclosure enclosure(model, AssumeComponentwiseMonotone{});
    const auto transitions = checked(OnDemandTransitions<decltype(enclosure)>::create(
        grid, commands, enclosure, {}));
    auto workspace = checked(transitions.make_workspace());
    const FactoredAbstraction factored;

    // At three rooms each possible ordered neighbourhood occurs at every
    // coordinate. This also exercises all heater digits for each row.
    std::array<CellIndex, rooms> coordinates{};
    for (std::uint64_t state = 1; state <= grid.cell_count(); ++state) {
        checked(grid.decode({state}, coordinates));
        for (std::uint64_t command = 1; command <= commands.command_count(); ++command) {
            const auto box = checked(transitions.successors({state}, {command}, workspace));
            auto digits = command - 1;
            bool exits = false;
            for (std::size_t i = 0; i < rooms; ++i) {
                const auto sum = coordinates[(i + 2) % rooms] + coordinates[(i + 1) % rooms];
                const auto& local = factored.successors(sum, coordinates[i], digits % 3);
                digits /= 3;
                const auto& axis = box.axes[i];
                if (local.first == local.past_last) {
                    check(axis.count == 0, "Factored relation lost an ordinary successor.");
                } else {
                    check(axis.count == 1 && axis.intervals[0].first == local.first &&
                        axis.intervals[0].last + 1u == local.past_last,
                        "Factored relation disagrees on the ordinary successor range.");
                }
                exits |= local.exits;
            }
            check(exits == box.includes_outside, "Factored relation disagrees on a domain exit.");
        }
    }

    const BoxSuccessorCursor cursor(transitions);
    auto safe = checked(PackedStateSet::create(grid.cell_count()));
    safe.fill();
    checked(safe.set(outside_state, false));
    const auto predecessor = checked(ExplicitPredecessor<decltype(cursor)>::create(cursor, safe));
    auto builder = checked(DensePolicyBuilder::create(safe, commands.command_count()));
    const auto generic = checked(synthesize_safety_controller(
        predecessor, safe, std::move(builder), SafetyWitnessStorage::reuse_builder));
    const auto local = checked(FactoredSafetyPolicy::synthesize(rooms, factored));
    check(checked(generic.winning_domain().equals(safe)), "The winning domain lost a cell.");
    check(local.common_heater() == 0.3, "The common-heater certificate changed.");

    std::array<Real, rooms> observation{}, normal{}, explicit_command{}, local_command{};
    std::array<AxisBoundary, rooms> boundaries{};
    std::array<CellDigit, rooms> digits{};
    const Quantizer quantizer(grid);
    const QuantizationWorkspace scratch{normal, coordinates, boundaries};
    const auto compare_observation = [&] {
        const auto selected = checked(evaluate_state_feedback(
            observation, quantizer, generic, commands, scratch, explicit_command));
        check(std::holds_alternative<ApplyCommand>(selected), "Generic controller rejected a safe observation.");
        check(checked(local.evaluate(observation, digits, local_command)),
              "Factored controller rejected a safe observation.");
        check(local_command == explicit_command, "Ablation changed the smallest safe command.");
        auto in_place = digits;
        checked(local.evaluate_cells_in_place(in_place));
        for (std::size_t i = 0; i < rooms; ++i) {
            check(digits[i] == coordinates[i], "Ablation changed boundary ownership.");
            check(in_place[i] < heater_levels.size() && heater_levels[in_place[i]] == explicit_command[i],
                  "In-place command differs from the generic controller.");
        }
    };
    for (std::uint64_t state = 1; state <= grid.cell_count(); ++state) {
        checked(grid.decode({state}, coordinates));
        for (std::size_t i = 0; i < rooms; ++i) {
            observation[i] = minimum_temperature + Real{0.5} * coordinates[i];
        }
        compare_observation();
    }
    observation = {std::nextafter(18.5, 17.0), std::nextafter(18.5, 22.0), 22.0};
    compare_observation();
    observation[2] = std::nextafter(22.0, 23.0);
    local_command.fill(-1);
    check(!checked(local.evaluate(observation, digits, local_command)) &&
          local_command == std::array<Real, rooms>{-1, -1, -1},
          "Outside observation did not leave the command buffer untouched.");
    check(!local.evaluate(observation, digits, {}), "Wrong command dimension was accepted.");
    observation[0] = std::numeric_limits<Real>::quiet_NaN();
    check(!local.evaluate(observation, digits, local_command), "Nonfinite observation was accepted.");

    digits = {9, 1, 10};
    const auto original = digits;
    check(!local.evaluate_cells_in_place(digits) && digits == original,
          "Invalid digit changed the in-place observation.");
    check(!local.evaluate_cells_in_place(std::span(digits).first(2)) && digits == original,
          "Wrong digit count changed the in-place observation.");
}

void check_large_ring() {
    constexpr std::size_t rooms = 48;
    const FactoredAbstraction factored;
    const auto policy = checked(FactoredSafetyPolicy::synthesize(rooms, factored));
    std::array<Real, rooms> observation{}, command{};
    std::array<CellDigit, rooms> digits{};
    observation.fill(17);
    check(checked(policy.evaluate(observation, digits, command)),
          "The controller rejected a ring larger than the flat ID capacity.");
    for (const auto heater : command) {
        check(heater == 0.3, "Wrong heater at the lower comfort limit.");
    }
}

} // namespace

int main() {
    try {
        check_thermal_ablation();
        check_large_ring();
        std::cout << "Thermal factored abstraction and controller checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
