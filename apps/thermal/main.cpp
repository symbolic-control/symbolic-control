#include "factored.hpp"

#include <bit>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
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
using Clock = std::chrono::steady_clock;

enum class Solver { generic, factored };

struct Options {
    std::size_t rooms = 0;
    std::size_t threads = 1;
    Solver solver = Solver::generic;
    bool observe = false;
};

constexpr auto max_flat_rooms = std::numeric_limits<std::uint64_t>::digits10;

void usage(std::ostream& output) {
    output << "Usage: thermal --rooms N [--solver generic|factored] [--threads T] [--observe]\n";
}

std::size_t positive_integer(std::string_view argument) {
    std::size_t value = 0;
    const auto end = argument.data() + argument.size();
    const auto [next, error] = std::from_chars(argument.data(), end, value);
    if (error != std::errc{} || next != end || value == 0) {
        throw std::invalid_argument("Expected a positive integer.");
    }
    return value;
}

Options parse(int argc, char** argv) {
    Options options;
    for (int arg = 1; arg < argc; ++arg) {
        const std::string_view name(argv[arg]);
        if (name == "--observe") {
            options.observe = true;
            continue;
        }
        if (name != "--rooms" && name != "--threads" && name != "--solver") {
            throw std::invalid_argument("Unknown option " + std::string(name));
        }
        if (++arg == argc) {
            throw std::invalid_argument("Missing value for " + std::string(name));
        }
        const std::string_view value(argv[arg]);
        if (name == "--rooms") {
            options.rooms = positive_integer(value);
        } else if (name == "--threads") {
            options.threads = positive_integer(value);
        } else if (value == "generic") {
            options.solver = Solver::generic;
        } else if (value == "factored") {
            options.solver = Solver::factored;
        } else {
            throw std::invalid_argument("Expected --solver generic or --solver factored.");
        }
    }
    if (options.rooms < minimum_rooms) {
        throw std::invalid_argument("Use --rooms with at least three rooms.");
    }
    if (options.solver == Solver::generic && options.rooms > max_flat_rooms) {
        throw std::invalid_argument("The grid exceeds 64-bit state IDs. Use --solver factored.");
    }
    if (options.solver == Solver::factored && options.threads != 1) {
        throw std::invalid_argument("Use --solver generic for a multi-threaded run.");
    }
    return options;
}

template<class T>
T checked(Result<T> result) {
    if (!result) {
        throw std::runtime_error(result.error().operation + ": " + result.error().message);
    }
    return std::move(result).value();
}

void report_times(const Options& options, std::string_view solver, std::string_view backend,
                  Clock::time_point start, Clock::time_point abstracted, Clock::time_point synthesized)
{
    std::cout << std::setprecision(10)
              << "solver=" << solver << '\n'
              << "rooms=" << options.rooms << '\n'
              << "backend=" << backend << '\n'
              << "workers_requested=" << options.threads << '\n'
              << "abstraction_seconds=" << std::chrono::duration<double>(abstracted - start).count() << '\n'
              << "synthesis_seconds=" << std::chrono::duration<double>(synthesized - abstracted).count() << '\n'
              << "total_seconds=" << std::chrono::duration<double>(synthesized - start).count() << '\n';
}

void print_command(ConstVectorView heaters) {
    std::cout << "decision=apply_command\n";
    std::cout << "heaters=";
    for (std::size_t i = 0; i < heaters.size(); ++i) {
        if (i != 0) {
            std::cout << ' ';
        }
        std::cout << heaters[i];
    }
    std::cout << '\n';
}

void run_generic(const Options& options, ConstVectorView observation) {
    const auto start = Clock::now();
    const auto grid = checked(UniformGrid::create(
        std::vector<GridAxis>(options.rooms, temperature_axis)));
    const auto commands = checked(CartesianCommandSet::create(
        std::vector<ConstVectorView>(options.rooms, heater_levels)));
    const RingDynamics model(options.rooms);
    const MonotoneEnclosure enclosure(model, AssumeComponentwiseMonotone{});
    const auto transitions = checked(OnDemandTransitions<decltype(enclosure)>::create(
        grid, commands, enclosure, {}));
    const BoxSuccessorCursor cursor(transitions);
    const auto abstracted = Clock::now();

    auto safe = checked(PackedStateSet::create(grid.cell_count()));
    safe.fill();
    checked(safe.set(outside_state, false));
    const bool use_openmp = options.threads > 1 && openmp_available();
    const PredecessorExecution execution{
        .worker_count = options.threads,
        .backend = use_openmp ? PredecessorBackend::openmp : PredecessorBackend::cpp_threads,
        .witness_storage = ParallelWitnessStorage::compact_reuse
    };
    const auto predecessor = checked(ExplicitPredecessor<decltype(cursor)>::create(
        cursor, safe, execution));
    auto builder = checked(DensePolicyBuilder::create(safe, commands.command_count()));
    const auto policy = checked(synthesize_safety_controller(
        predecessor, safe, std::move(builder), SafetyWitnessStorage::reuse_builder));
    const auto synthesized = Clock::now();

    std::uint64_t winning_states = 0;
    for (const auto word : policy.winning_domain().words()) {
        winning_states += std::popcount(word);
    }
    report_times(options, "generic", use_openmp ? "openmp" : "cpp_threads",
                 start, abstracted, synthesized);
    std::cout << "ordinary_states=" << grid.cell_count() << '\n'
              << "winning_states=" << winning_states << '\n'
              << "winning_percent=" << 100.0L * winning_states / grid.cell_count() << '\n';

    if (!observation.empty()) {
        std::vector<Real> normalized(options.rooms), heaters(options.rooms);
        std::vector<CellIndex> cells(options.rooms);
        std::vector<AxisBoundary> boundaries(options.rooms);
        const Quantizer quantizer(grid);
        const auto decision = checked(evaluate_state_feedback(
            observation, quantizer, policy, commands, {normalized, cells, boundaries}, heaters));
        if (const auto* outside = std::get_if<OutsideWinningDomain>(&decision)) {
            std::cout << (outside->reason == OutsideReason::outside_physical_domain
                ? "decision=outside_physical_domain\n" : "decision=outside_winning_domain\n");
        } else if (std::holds_alternative<ApplyCommand>(decision)) {
            print_command(heaters);
        } else {
            throw std::runtime_error("Unexpected termination in a thermal safety controller.");
        }
    }
}

void run_factored(const Options& options, ConstVectorView observation) {
    const auto start = Clock::now();
    const FactoredAbstraction abstraction;
    const auto abstracted = Clock::now();
    const auto policy = checked(FactoredSafetyPolicy::synthesize(options.rooms, abstraction));
    const auto synthesized = Clock::now();

    const auto state_count = options.rooms <= max_flat_rooms
        ? "1" + std::string(options.rooms, '0') : "10^" + std::to_string(options.rooms);
    report_times(options, "factored", "serial", start, abstracted, synthesized);
    std::cout << "ordinary_states=" << state_count << '\n'
              << "winning_states=" << state_count << '\n'
              << "winning_percent=100\n";
    if (const auto level = policy.common_heater()) {
        std::cout << "common_heater=" << *level << '\n';
    }

    if (!observation.empty()) {
        std::vector<CellDigit> cells(options.rooms);
        std::vector<Real> heaters(options.rooms);
        if (checked(policy.evaluate(observation, cells, heaters))) {
            print_command(heaters);
        } else {
            std::cout << "decision=outside_physical_domain\n";
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        usage(std::cout);
        return 0;
    }
    try {
        const auto options = parse(argc, argv);
        std::vector<symbolic::Real> observation;
        if (options.observe) {
            observation.resize(options.rooms);
            for (auto& temperature : observation) {
                if (!(std::cin >> temperature)) {
                    throw std::invalid_argument("Expected one temperature per room on stdin.");
                }
            }
        }
        if (options.solver == Solver::generic) {
            run_generic(options, observation);
        } else {
            run_factored(options, observation);
        }
    } catch (const std::exception& error) {
        std::cerr << "thermal: " << error.what() << '\n';
        return 1;
    }
}
