#include "naive_transitions.hpp"
#include "observation_io.hpp"
#include "peak_rss.hpp"
#ifdef SYMBOLIC_THERMAL_CUDA
#include "cuda/device.hpp"
#include "cuda/model.hpp"
#endif

#include <algorithm>
#include <bit>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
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

enum class Solver { generic, cuda, naive, factored, common_heater };

bool uses_flat_grid(Solver solver) {
    return solver == Solver::generic || solver == Solver::cuda || solver == Solver::naive;
}

struct NamedStencil {
    std::string_view name;
    StencilKernel kernel;
};

constexpr NamedStencil stencil_choices[] = {
    {"table", StencilKernel::table}, {"threshold", StencilKernel::threshold}, {"simd", StencilKernel::simd}
};

struct Options {
    std::size_t rooms = 0;
    std::size_t threads = 1;
    Solver solver = Solver::generic;
    bool observe = false;
    bool baseline_text_io = false;
    bool full_grid_shortcut = false;
    bool simd_enclosure = false;
    std::optional<DigitFiles> digit_files;
    std::optional<std::filesystem::path> broadcast_cells;
    std::optional<NamedStencil> stencil;
};

constexpr auto max_flat_rooms = std::numeric_limits<std::uint64_t>::digits10;

void usage(std::ostream& output) {
    output << "Usage: thermal --rooms N [--solver naive|generic|cuda|factored|common-heater] [--threads T]\n"
              "       [--observe [--baseline-text-io] | --observe-digits CELLS.bin HEATERS.bin\n"
              "        | --observe-cells CELLS.bin (common-heater broadcast)]\n"
              "       [--stencil table|threshold|simd] [--full-grid-pre (generic solver)]\n"
              "       [--simd-enclosure (generic solver)]\n"
              "       naive stores all transitions and runs serially. N must be at least 3.\n";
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
        if (name == "--full-grid-pre") {
            options.full_grid_shortcut = true;
            continue;
        }
        if (name == "--simd-enclosure") {
            options.simd_enclosure = true;
            continue;
        }
        if (name == "--observe") {
            options.observe = true;
            continue;
        }
        if (name == "--baseline-text-io") {
            options.baseline_text_io = true;
            continue;
        }
        if (name == "--observe-digits") {
            if (argc - arg < 3 || options.digit_files) {
                throw std::invalid_argument("Use --observe-digits with one input and one output file.");
            }
            options.digit_files = DigitFiles{argv[arg + 1], argv[arg + 2]};
            arg += 2;
            continue;
        }
        if (name == "--observe-cells") {
            if (++arg == argc || options.broadcast_cells) {
                throw std::invalid_argument("Use --observe-cells with one input file.");
            }
            options.broadcast_cells = argv[arg];
            continue;
        }
        if (name != "--rooms" && name != "--threads" && name != "--solver" && name != "--stencil") {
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
        } else if (name == "--stencil") {
            const auto choice = std::ranges::find(stencil_choices, value, &NamedStencil::name);
            if (choice == std::end(stencil_choices)) {
                throw std::invalid_argument("Expected --stencil table, threshold or simd.");
            }
            options.stencil = *choice;
        } else if (value == "generic") {
            options.solver = Solver::generic;
        } else if (value == "cuda") {
            options.solver = Solver::cuda;
        } else if (value == "naive") {
            options.solver = Solver::naive;
        } else if (value == "factored") {
            options.solver = Solver::factored;
        } else if (value == "common-heater") {
            options.solver = Solver::common_heater;
        } else {
            throw std::invalid_argument("Expected --solver naive, generic, cuda, factored or common-heater.");
        }
    }
    if ((options.observe && options.digit_files) || (options.baseline_text_io && !options.observe)) {
        throw std::invalid_argument("Select one observation format. --baseline-text-io requires --observe.");
    }
    if (options.broadcast_cells && (options.solver != Solver::common_heater ||
                                   options.observe || options.digit_files)) {
        throw std::invalid_argument("--observe-cells selects the common-heater binary input and broadcast output.");
    }
    if (options.solver == Solver::common_heater && (options.threads != 1 || options.baseline_text_io)) {
        throw std::invalid_argument("The common-heater solver uses serial, streaming observation I/O.");
    }
    if (options.solver == Solver::cuda) {
#ifndef SYMBOLIC_THERMAL_CUDA
        throw std::invalid_argument("--solver cuda requires a CUDA=1 build.");
#endif
        if (options.threads != 1)
            throw std::invalid_argument("--threads sets CPU parallelism. Omit it with --solver cuda.");
    }
    if (options.rooms < minimum_rooms) {
        throw std::invalid_argument("Use --rooms with at least three rooms.");
    }
    if (options.solver == Solver::naive && options.threads != 1) {
        throw std::invalid_argument("The naive baseline uses one worker. Use --threads 1 or omit --threads.");
    }
    if (options.full_grid_shortcut && options.solver != Solver::generic) {
        throw std::invalid_argument("--full-grid-pre requires the generic predecessor.");
    }
    if (options.simd_enclosure && options.solver != Solver::generic) {
        throw std::invalid_argument("--simd-enclosure requires --solver generic.");
    }
    if (uses_flat_grid(options.solver) && options.rooms > max_flat_rooms) {
        throw std::invalid_argument("The grid exceeds 64-bit state IDs. Use --solver factored.");
    }
    const bool observing = options.observe || options.digit_files.has_value();
    if (options.stencil && (options.solver != Solver::factored || !observing)) {
        throw std::invalid_argument("--stencil requires a factored observation.");
    }
    if (options.solver == Solver::factored && options.threads > 1 && (!observing || !openmp_available())) {
        throw std::invalid_argument("Multiple factored workers require an observation and an OPENMP=1 build.");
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
                  Clock::duration abstraction, Clock::duration synthesis)
{
    std::cout << std::setprecision(10)
              << "solver=" << solver << '\n'
              << "rooms=" << options.rooms << '\n'
              << "backend=" << backend << '\n'
              << "workers_requested=" << options.threads << '\n'
              << "abstraction_seconds=" << std::chrono::duration<double>(abstraction).count() << '\n'
              << "synthesis_seconds=" << std::chrono::duration<double>(synthesis).count() << '\n'
              << "total_seconds=" << std::chrono::duration<double>(abstraction + synthesis).count() << '\n';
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

void run_flat(const Options& options, ConstVectorView observation) {
    const bool naive = options.solver == Solver::naive;
    PhaseRss rss;
    if (naive) rss.begin();
    const auto start = Clock::now();
    const auto grid = checked(UniformGrid::create(
        std::vector<GridAxis>(options.rooms, temperature_axis)));
    const auto commands = checked(CartesianCommandSet::create(
        std::vector<ConstVectorView>(options.rooms, heater_levels)));
    const RingDynamics model(options.rooms,
                             options.simd_enclosure ? enclose_ring_point_simd : nullptr);
    const MonotoneEnclosure enclosure(model, AssumeComponentwiseMonotone{});
    const auto transitions = checked(OnDemandTransitions<decltype(enclosure)>::create(
        grid, commands, enclosure, {}));
    const BoxSuccessorCursor cursor(transitions);
    std::optional<NaiveTransitions> table;
    if (naive) table.emplace(checked(NaiveTransitions::materialize(cursor)));
#ifdef SYMBOLIC_THERMAL_CUDA
    std::optional<gpu::Grid> device_grid;
    if (options.solver == Solver::cuda) {
        device_grid = gpu::make_grid(options.rooms);
        gpu::check_capacity(*device_grid);
    }
#endif
    const auto abstracted = Clock::now();
    PhaseRss::KiB abstraction_peak;
    auto synthesis_start = abstracted;
    if (naive) {
        abstraction_peak = rss.finish();
        rss.begin();
        synthesis_start = Clock::now();
    }

    auto safe = checked(PackedStateSet::create(grid.cell_count()));
    safe.fill();
    checked(safe.set(outside_state, false));
    const bool use_openmp = options.threads > 1 && openmp_available();
    const PredecessorExecution execution{
        .worker_count = options.threads,
        .backend = use_openmp ? PredecessorBackend::openmp : PredecessorBackend::cpp_threads,
        .witness_storage = ParallelWitnessStorage::compact_reuse,
        .full_grid_shortcut = options.full_grid_shortcut
    };
    const auto synthesize = [&](const auto& relation) {
        using Relation = std::remove_cvref_t<decltype(relation)>;
        const auto predecessor = checked(ExplicitPredecessor<Relation>::create(relation, safe, execution));
        auto builder = checked(DensePolicyBuilder::create(safe, commands.command_count()));
        return checked(synthesize_safety_controller(
            predecessor, safe, std::move(builder), SafetyWitnessStorage::reuse_builder));
    };
    unsigned gpu_passes = 0;
    const auto policy = [&] {
#ifdef SYMBOLIC_THERMAL_CUDA
        if (device_grid) {
            auto builder = checked(DensePolicyBuilder::create(safe, commands.command_count()));
            gpu_passes = gpu::solve(*device_grid, safe.words().data(),
                [](void* context, std::uint64_t state, std::uint32_t command) {
                    checked(static_cast<DensePolicyBuilder*>(context)->record_command({state}, {command}));
                }, &builder);
            return checked(std::move(builder).finish(builder.recorded_domain()));
        }
#endif
        return table ? synthesize(*table) : synthesize(cursor);
    }();
    const auto synthesized = Clock::now();
    const auto synthesis_peak = naive ? rss.finish() : std::nullopt;

    std::uint64_t winning_states = 0;
    for (const auto word : policy.winning_domain().words()) {
        winning_states += std::popcount(word);
    }
    if (options.solver == Solver::cuda) {
        report_times(options, "cuda", "cuda", abstracted - start, synthesized - synthesis_start);
        std::cout << "fixed_point_passes=" << gpu_passes << '\n';
    } else {
        report_times(options, naive ? "naive" : "generic", naive ? "serial" : (use_openmp ? "openmp" : "cpp_threads"),
                     abstracted - start, synthesized - synthesis_start);
    }
    if (table) {
        print_peak(std::cout, "abstraction_peak_rss_kib", abstraction_peak);
        print_peak(std::cout, "synthesis_peak_rss_kib", synthesis_peak);
        print_peak(std::cout, "peak_rss_kib", rss.overall());
        std::cout << "state_command_pairs=" << table->row_count() << '\n'
                  << "stored_successors=" << table->edge_count() << '\n';
    }
    std::cout << "full_grid_pre=" << (options.full_grid_shortcut ? "on" : "off") << '\n'
              << "simd_enclosure=" << (options.simd_enclosure ? "on" : "off") << '\n'
              << "ordinary_states=" << grid.cell_count() << '\n'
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
            if (options.digit_files) {
                write_generic_heaters(*options.digit_files, heaters);
                std::cout << "decision=apply_command\n";
            } else {
                print_command(heaters);
            }
        } else {
            throw std::runtime_error("Unexpected termination in a thermal safety controller.");
        }
    }
}

void report_full_domain(std::size_t rooms) {
    const auto count = rooms <= max_flat_rooms
        ? "1" + std::string(rooms, '0') : "10^" + std::to_string(rooms);
    std::cout << "ordinary_states=" << count << '\n'
              << "winning_states=" << count << '\n'
              << "winning_percent=100\n";
}

void run_common_heater(const Options& options) {
    const auto start = Clock::now();
    const auto policy = checked(CommonHeaterPolicy::synthesize(options.rooms));
    const auto synthesized = Clock::now();
    report_times(options, "common-heater", "serial", Clock::duration::zero(), synthesized - start);
    report_full_domain(options.rooms);
    std::cout << "common_heater=" << policy.heater_level() << '\n';

    if (options.observe) {
        if (!read_comfort_membership(std::cin, options.rooms)) {
            std::cout << "decision=outside_physical_domain\n";
            return;
        }
    } else if (options.broadcast_cells) {
        validate_cell_file(*options.broadcast_cells, options.rooms);
    } else if (options.digit_files) {
        write_common_heaters(*options.digit_files, policy);
    } else {
        return;
    }
    std::cout << "decision=apply_command\nbroadcast_digit=" << static_cast<unsigned>(policy.heater_digit())
              << "\nrepeat=" << policy.room_count() << '\n';
}

void run_factored(const Options& options, ConstVectorView observation) {
    const bool compact_text = options.observe && !options.baseline_text_io;
    std::vector<CellDigit> text_cells;
    if (compact_text) {
        text_cells = read_temperature_cells(std::cin, options.rooms);
    }
    const auto start = Clock::now();
    const FactoredAbstraction abstraction;
    const auto abstracted = Clock::now();
    const auto stencil = options.stencil.value_or(stencil_choices[0]);
    const auto policy = checked(FactoredSafetyPolicy::synthesize(
        options.rooms, abstraction, {stencil.kernel, options.threads}));
    const auto synthesized = Clock::now();

    report_times(options, "factored", options.threads == 1 ? "serial" : "openmp",
                 abstracted - start, synthesized - abstracted);
    if (options.observe || options.digit_files) {
        std::cout << "stencil=" << stencil.name << '\n';
    }
    report_full_domain(options.rooms);
    if (const auto level = policy.common_heater()) {
        std::cout << "common_heater=" << *level << '\n';
    }

    if (options.digit_files) {
        write_factored_heaters(*options.digit_files, policy);
        std::cout << "decision=apply_command\n";
    } else if (compact_text) {
        if (text_cells.empty()) {
            std::cout << "decision=outside_physical_domain\n";
        } else {
            checked(policy.evaluate_cells_in_place(text_cells));
            print_heater_digits(std::cout, text_cells);
        }
    } else if (!observation.empty()) {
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
        if (options.observe && !options.baseline_text_io) {
            std::ios::sync_with_stdio(false);
            std::cin.tie(nullptr);
        }
        if (options.digit_files && uses_flat_grid(options.solver)) {
            observation = read_cell_representatives(*options.digit_files, options.rooms);
        } else if (options.observe && (uses_flat_grid(options.solver) || options.baseline_text_io)) {
            observation.resize(options.rooms);
            for (auto& temperature : observation) {
                if (!(std::cin >> temperature)) {
                    throw std::invalid_argument("Expected one temperature per room on stdin.");
                }
            }
        }
        if (uses_flat_grid(options.solver)) {
            run_flat(options, observation);
        } else if (options.solver == Solver::factored) {
            run_factored(options, observation);
        } else {
            run_common_heater(options);
        }
        std::cout.flush();
        if (!std::cout) {
            throw std::runtime_error("Cannot write thermal results to stdout.");
        }
    } catch (const std::exception& error) {
        std::cerr << "thermal: " << error.what() << '\n';
        return 1;
    }
}
