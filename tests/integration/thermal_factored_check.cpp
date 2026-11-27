#include "../../apps/thermal/common_heater.hpp"
#include "../../apps/thermal/factored.hpp"
#include "../../apps/thermal/naive_transitions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <symbolic/controllers/dense_policy_builder.hpp>
#include <symbolic/controllers/state_feedback_controller.hpp>
#include <symbolic/execution/openmp.hpp>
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
    const RingDynamics simd_model(rooms, enclose_ring_point_simd);
    const MonotoneEnclosure enclosure(model, AssumeComponentwiseMonotone{});
    const MonotoneEnclosure simd_enclosure(simd_model, AssumeComponentwiseMonotone{});
    const auto transitions = checked(OnDemandTransitions<decltype(enclosure)>::create(
        grid, commands, enclosure, {}));
    const auto simd_transitions = checked(OnDemandTransitions<decltype(simd_enclosure)>::create(
        grid, commands, simd_enclosure, {}));
    auto workspace = checked(transitions.make_workspace());
    const FactoredAbstraction factored;

    auto scalar_point_workspace = checked(model.make_workspace());
    auto simd_point_workspace = checked(simd_model.make_workspace());
    std::array<Real, rooms> cell_lower{}, cell_upper{}, command_values{};
    std::array<Real, rooms> scalar_lower{}, scalar_upper{}, simd_lower{}, simd_upper{};
    const auto compare_bounds = [&](ConstVectorView point) {
        checked(model.evaluate_enclosed(
            point, command_values, {}, {scalar_lower, scalar_upper}, scalar_point_workspace));
        checked(simd_model.evaluate_enclosed(
            point, command_values, {}, {simd_lower, simd_upper}, simd_point_workspace));
        check(scalar_lower == simd_lower && scalar_upper == simd_upper,
              "SIMD changed an outward-rounded thermal bound.");
    };

    // At three rooms each possible ordered neighbourhood occurs at every
    // coordinate. This also exercises all heater digits for each row.
    std::array<CellIndex, rooms> coordinates{};
    for (std::uint64_t state = 1; state <= grid.cell_count(); ++state) {
        checked(grid.decode({state}, coordinates));
        checked(grid.cell_bounds({state}, {cell_lower, cell_upper}));
        for (std::uint64_t command = 1; command <= commands.command_count(); ++command) {
            checked(commands.command({command}, command_values));
            compare_bounds(cell_lower);
            compare_bounds(cell_upper);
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
    const auto eager = checked(NaiveTransitions::materialize(cursor));
    auto eager_ws = checked(eager.make_workspace());
    auto cursor_ws = checked(cursor.make_workspace());
    std::size_t edges = 0;
    for (std::uint64_t s = 0; s <= grid.cell_count(); ++s) {
        for (std::uint64_t u = 1; u <= commands.command_count(); ++u) {
            checked(cursor.start({s}, {u}, cursor_ws));
            checked(eager.start({s}, {u}, eager_ws));
            for (;;) {
                const auto expected = checked(cursor.next(cursor_ws));
                check(checked(eager.next(eager_ws)) == expected, "Eager thermal row changed a successor.");
                if (!expected) break;
                if (s != 0) ++edges;
            }
        }
    }
    check(eager.row_count() == grid.cell_count() * commands.command_count() && eager.edge_count() == edges,
          "Eager abstraction counts disagree with the enumerated relation.");
    auto safe = checked(PackedStateSet::create(grid.cell_count()));
    safe.fill();
    checked(safe.set(outside_state, false));
    const auto predecessor = checked(ExplicitPredecessor<decltype(cursor)>::create(cursor, safe));
    auto builder = checked(DensePolicyBuilder::create(safe, commands.command_count()));
    const auto generic = checked(synthesize_safety_controller(
        predecessor, safe, std::move(builder), SafetyWitnessStorage::reuse_builder));
    const BoxSuccessorCursor simd_cursor(simd_transitions);
    const auto simd_pre = checked(ExplicitPredecessor<decltype(simd_cursor)>::create(simd_cursor, safe));
    auto simd_builder = checked(DensePolicyBuilder::create(safe, commands.command_count()));
    const auto vectorized_generic = checked(synthesize_safety_controller(
        simd_pre, safe, std::move(simd_builder), SafetyWitnessStorage::reuse_builder));
    check(checked(vectorized_generic.winning_domain().equals(generic.winning_domain())),
          "SIMD enclosure changed the maximal safety domain.");
    const auto eager_pre = checked(ExplicitPredecessor<NaiveTransitions>::create(eager, safe));
    auto eager_builder = checked(DensePolicyBuilder::create(safe, commands.command_count()));
    const auto naive = checked(synthesize_safety_controller(
        eager_pre, safe, std::move(eager_builder), SafetyWitnessStorage::reuse_builder));
    check(checked(naive.winning_domain().equals(generic.winning_domain())), "Eager safety domain changed.");
    const auto grid_pre = checked(ExplicitPredecessor<decltype(cursor)>::create(
        cursor, safe, {.worker_count = 3, .full_grid_shortcut = true}));
    auto grid_builder = checked(DensePolicyBuilder::create(safe, commands.command_count()));
    const auto compact = checked(synthesize_safety_controller(
        grid_pre, safe, std::move(grid_builder), SafetyWitnessStorage::reuse_builder));
    check(checked(compact.winning_domain().equals(generic.winning_domain())),
          "Full-grid containment changed the maximal safety domain.");
    const auto local = checked(FactoredSafetyPolicy::synthesize(rooms, factored));
    const auto simd = checked(FactoredSafetyPolicy::synthesize(rooms, factored, {StencilKernel::simd, 1}));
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
        auto vectorized = digits;
        checked(simd.evaluate_cells_in_place(vectorized));
        check(vectorized == in_place, "SIMD disagrees with the minimum certified heater.");
        for (std::size_t i = 0; i < rooms; ++i) {
            check(digits[i] == coordinates[i], "Ablation changed boundary ownership.");
            check(in_place[i] < heater_levels.size() && heater_levels[in_place[i]] == explicit_command[i],
                  "In-place command differs from the generic controller.");
        }
    };
    for (std::uint64_t state = 1; state <= grid.cell_count(); ++state) {
        check(std::get<ApplyCommand>(checked(vectorized_generic.query({state}))).command ==
              std::get<ApplyCommand>(checked(generic.query({state}))).command,
              "SIMD enclosure changed the selected heater vector.");
        check(std::get<ApplyCommand>(checked(naive.query({state}))).command ==
              std::get<ApplyCommand>(checked(generic.query({state}))).command,
              "Eager synthesis changed the selected heater vector.");
        check(std::get<ApplyCommand>(checked(compact.query({state}))).command ==
              std::get<ApplyCommand>(checked(generic.query({state}))).command,
              "Full-grid containment changed the selected command.");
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
    check(!simd.evaluate_cells_in_place(digits) && digits == original,
          "Invalid digit changed the SIMD in-place observation.");
    check(!local.evaluate_cells_in_place(std::span(digits).first(2)) && digits == original,
          "Wrong digit count changed the in-place observation.");
}

void check_threshold_certificate() {
    LocalHeaterMasks masks{};
    for (int sum = 0; sum < neighbour_sums; ++sum) {
        for (int own = 0; own < cells_per_room; ++own) {
            masks[sum][own] = sum + (own >= 6) < 8 ? 0b110 : 0b101;
        }
    }
    const auto rule = HeaterThreshold::certify(masks);
    check(rule && rule->sum_cutoff == 8 && rule->own_cutoff == 6, "Wrong derived cutoffs.");
    for (const auto incompatible : {0b110, 0b100, 0b000}) {
        masks.back().back() = static_cast<std::uint8_t>(incompatible);
        check(!HeaterThreshold::certify(masks), "An incompatible row passed threshold certification.");
    }
}

void check_stencil_windows() {
    const FactoredAbstraction abstraction;
    const auto bad_workers = FactoredSafetyPolicy::synthesize(3, abstraction, {StencilKernel::simd, 0});
    check(!bad_workers, "Accepted a zero stencil worker limit.");
    if (!openmp_available()) {
        check(!FactoredSafetyPolicy::synthesize(3, abstraction, {StencilKernel::simd, 2}),
              "Accepted multiple factored workers without OpenMP.");
    }
    // The centres of consecutive triples exercise all 1,000 ordered neighbourhoods
    // inside the vector body. The two extra input digits supply wraparound halos.
    constexpr std::size_t tile = stencil_block_rooms;
    const std::size_t lengths[]{3, 7, 8, 15, 16, 17, 31, 32, 33, 63, 64, 65,
                                tile - 1, tile, tile + 1, 2 * tile + 3};
    for (const auto n : lengths) {
        std::vector<CellDigit> window{0};
        window.reserve(n + 2);
        constexpr int divisor[]{100, 10, 1};
        for (std::size_t i = 0; i < n; ++i) {
            window.push_back(static_cast<CellDigit>((i / 3 / divisor[i % 3]) % 10));
        }
        window.front() = window.back();
        window.push_back(window[1]);
        const auto cells = std::span<const CellDigit>(window).subspan(1, n);
        const auto reference = checked(FactoredSafetyPolicy::synthesize(n, abstraction));
        std::vector<HeaterDigit> expected(n);
        std::vector<Real> temperatures(n);
        for (std::size_t i = 0; i < n; ++i) {
            expected[i] = reference.minimum_heater_digit(window[i], window[i + 1], window[i + 2]);
            temperatures[i] = minimum_temperature + Real{0.5} * cells[i];
        }
        for (const auto kernel : {StencilKernel::table, StencilKernel::threshold, StencilKernel::simd}) {
            for (const auto workers : {1u, 3u}) {
                if (workers > 1 && !openmp_available()) {
                    continue;
                }
                const auto policy = checked(FactoredSafetyPolicy::synthesize(n, abstraction, {kernel, workers}));
                std::vector<HeaterDigit> guarded(n + 2, 255);
                auto output = std::span(guarded).subspan(1, n);
                policy.evaluate_window_unchecked(window, output);
                check(std::ranges::equal(output, expected) && guarded.front() == 255 && guarded.back() == 255,
                      "A stencil lane, tail or guard byte is incorrect.");
                std::copy(cells.begin(), cells.end(), output.begin());
                checked(policy.evaluate_cells_in_place(output));
                check(std::ranges::equal(output, expected), "In-place stencil lost a tile or ring neighbour.");
                std::vector<Real> levels(n);
                check(checked(policy.evaluate(temperatures, output, levels)) && std::ranges::equal(output, cells),
                      "Concrete stencil changed the quantized observation.");
                for (std::size_t i = 0; i < n; ++i) {
                    check(levels[i] == heater_levels[expected[i]], "Concrete stencil returned a different heater.");
                }
            }
        }
    }
}

void check_common_heater() {
    const std::array<WholeBoxImage, 3> expected{{{16190, 20965}, {17081, 21721}, {17972, 22477}}};
    for (std::size_t digit = 0; digit < expected.size(); ++digit) {
        const auto image = whole_box_image(digit);
        check(image.lower == expected[digit].lower && image.upper == expected[digit].upper,
              "Whole-box bounds disagree with the exact model.");
        check(image.inside_comfort() == (digit == 1), "Wrong constant heater certificate.");
    }
    check(!CommonHeaterPolicy::synthesize(2), "Accepted an invalid ring size.");
    const auto common = checked(CommonHeaterPolicy::synthesize(1'000'000'000));
    const FactoredAbstraction abstraction;
    const auto local = checked(FactoredSafetyPolicy::synthesize(3, abstraction));
    check(common.room_count() == 1'000'000'000 && local.common_heater() == common.heater_level(),
          "Broadcast certificate differs from the independently synthesized common heater.");
    for (int sum = 0; sum < neighbour_sums; ++sum) {
        for (int own = 0; own < cells_per_room; ++own) {
            const auto& row = abstraction.successors(sum, own, common.heater_digit());
            check(!row.exits && row.first < row.past_last, "Broadcast command lost an ordinary cell.");
        }
    }
    check(common.heater_digit() != local.minimum_heater_digit(9, 9, 9),
          "The test must distinguish a common heater from the local minimum.");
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
        check_threshold_certificate();
        check_stencil_windows();
        check_large_ring();
        check_common_heater();
        std::cout << "Thermal factored abstraction and controller checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
