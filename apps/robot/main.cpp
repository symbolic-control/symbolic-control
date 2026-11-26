#include "eager_transitions.hpp"
#include "output.hpp"

#include <symbolic/controllers/automaton_controller.hpp>
#include <symbolic/controllers/dense_policy_builder.hpp>
#include <symbolic/specifications/product_specification.hpp>
#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/synthesis/initial_domain.hpp>
#include <symbolic/synthesis/reachability_controller.hpp>
#include <symbolic/transitions/product_provider.hpp>

#include <bit>
#include <charconv>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <random>

namespace robot {
using namespace symbolic;

using Product = ProductTransitionProvider<EagerTransitions, Labels, DenseDfa>;

template<class T>
T number(std::string_view text)
{
    T value{};
    auto [end, ec] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (ec != std::errc{} || end != text.data() + text.size())
        throw std::invalid_argument("Expected a nonnegative integer, got '" + std::string(text) + "'.");
    return value;
}

Options options(int argc, char** argv)
{
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string_view flag = argv[i];
        if (flag == "--help" || flag == "-h") {
            std::cout << "robot [--output FILE] [--seed N] [--runs N] [--max-steps N]\n"
                         "Always runs the two example starts. --runs adds repetitions from (6.8,9,0).\n";
            std::exit(0);
        }
        if (i + 1 >= argc) throw std::invalid_argument("Missing value for " + std::string(flag));
        const std::string_view arg = argv[++i];
        if (flag == "--output") o.output = arg;
        else if (flag == "--seed") o.seed = number<std::uint64_t>(arg);
        else if (flag == "--runs") o.runs = number<unsigned>(arg);
        else if (flag == "--max-steps") o.max_steps = number<unsigned>(arg);
        else throw std::invalid_argument("Unknown option " + std::string(flag));
    }
    if (o.output.empty()) throw std::invalid_argument("Expected an output filename.");
    return o;
}

std::uint64_t count_set(const PackedStateSet& set)
{
    std::uint64_t n = 0;
    for (auto word : set.words()) n += std::popcount(word);
    return n;
}

std::string_view status_for(OutsideReason reason)
{
    switch (reason) {
    case OutsideReason::outside_physical_domain: return "outside_physical_domain";
    case OutsideReason::inadmissible: return "inadmissible";
    case OutsideReason::automaton_rejected: return "automaton_rejected";
    case OutsideReason::outside_winning_domain: return "outside_winning_domain";
    }
    throw std::logic_error("Unknown feedback decision.");
}

Trajectory simulate(State start, std::string_view group, unsigned max_steps, std::mt19937_64& rng,
                    const Quantizer<RegionBoundaryPolicy>& quantizer, const CartesianCommandSet& commands,
                    const Labels& labels, const DenseDfa& dfa, const ProductStateSpace& encoding,
                    const PackedStateSet& admissible, const DensePolicy& policy)
{
    AutomatonControllerMemory memory;
    auto label_ws = checked(labels.make_workspace());
    State normalized{};
    std::array<CellIndex, 3> coords{};
    std::array<AxisBoundary, 3> boundaries{};
    Trajectory run{group, "step_limit", {start}, {}, {}};
    for (;;) {
        Control command{};
        const auto decision = checked(evaluate_automaton_feedback(
            run.states.back(), quantizer, labels, dfa, encoding, admissible, policy, commands,
            memory, {normalized, coords, boundaries}, label_ws, command));
        if (std::holds_alternative<TargetReached>(decision)) {
            run.status = "accepted";
            break;
        }
        if (const auto* outside = std::get_if<OutsideWinningDomain>(&decision)) {
            run.status = status_for(outside->reason);
            break;
        }
        if (run.controls.size() == max_steps) break;
        State w{};
        for (std::size_t i = 0; i < w.size(); ++i) {
            // The top 53 engine bits give a repeatable uniform draw in [0,1).
            const double fraction = static_cast<double>(rng() >> 11) * 0x1p-53;
            w[i] = noise_lower[i] + fraction * (noise_upper[i] - noise_lower[i]);
        }
        const State next = step(run.states.back(), command, w);
        run.controls.push_back(command);
        run.disturbances.push_back(w);
        run.states.push_back(next);
    }
    return run;
}

void report(std::string_view phase, Measurement m)
{
    std::cout << phase << ": " << std::fixed << std::setprecision(3) << m.seconds << " s, ";
    if (m.peak_rss_bytes) std::cout << *m.peak_rss_bytes / 1048576.0 << " MiB peak RSS";
    else std::cout << "phase peak RSS unavailable";
    std::cout << std::endl;
}

void run(const Options& o)
{
    std::cout << "Building the serial physical abstraction..." << std::endl;
    PhaseTimer abs_timer;
    const auto grid = checked(UniformGrid::create(axes));
    const auto commands = checked(CartesianCommandSet::create(std::array{ConstVectorView{speeds}, ConstVectorView{turns}}));
    const Unicycle model;
    using Enclosure = BoundedDerivativeEnclosure<Unicycle, Unicycle>;
    const auto enclosure = checked(Enclosure::create(model, model));
    const auto on_demand = checked(OnDemandTransitions<Enclosure>::create(
        std::cref(grid), std::cref(commands), std::cref(enclosure), {noise_lower, noise_upper}, 0));
    const EagerTransitions graph{BoxSuccessorCursor{on_demand}};
    const auto abs_profile = abs_timer.finish();
    report("Abstraction", abs_profile);

    std::cout << "Synthesizing the reachability controller..." << std::endl;
    PhaseTimer synth_timer;
    auto physical = checked(PackedStateSet::create(grid.cell_count()));
    const Labels labels(grid, physical);
    for (std::uint64_t id = 1; id <= grid.cell_count(); ++id)
        if (!labels.obstacle(StateId{id})) checked(physical.set(StateId{id}));
    const auto dfa = make_task();
    const auto product = checked(Product::create(graph, labels, dfa, physical));
    const auto& encoding = product.encoding();
    const auto product_universe = checked(PackedStateSet::create(encoding.ordinary_state_count()));
    const auto spec = checked(make_product_specification(encoding, dfa, physical, product_universe));
    const auto predecessor = checked(ExplicitPredecessor<Product>::create(std::cref(product), std::cref(product_universe)));
    auto builder = checked(DensePolicyBuilder::create(product_universe, graph.command_count()));
    const auto policy = checked(synthesize_reachability_controller(predecessor, spec.target, spec.admissible, std::move(builder)));
    const auto initial = checked(compute_initial_domain(encoding, labels, dfa, physical, policy.winning_domain()));
    const Counts counts{grid.cell_count(), commands.command_count(), graph.edge_count(),
                        count_set(policy.winning_domain()), count_set(initial)};
    const auto synth_profile = synth_timer.finish();
    report("Synthesis", synth_profile);
    std::cout << "Winning initial cells: " << counts.initial_winning << '/' << counts.cells << std::endl;

    const Quantizer<RegionBoundaryPolicy> quantizer(grid);
    std::mt19937_64 rng(o.seed);
    std::vector<Trajectory> trajectories;
    auto add = [&](State start, std::string_view group) {
        trajectories.push_back(simulate(start, group, o.max_steps, rng, quantizer, commands,
                                        labels, dfa, encoding, physical, policy));
    };
    add({0.5, 4.5, 0}, "examples");
    add({0.5, 4.0, 0}, "examples");
    for (unsigned i = 0; i < o.runs; ++i) add({6.8, 9, 0}, "repetitions");
    save_json(o, counts, abs_profile, synth_profile, trajectories);
    const auto accepted = std::ranges::count(trajectories, "accepted", &Trajectory::status);
    std::cout << "Accepted " << accepted << '/' << trajectories.size() << " trajectories. Wrote " << o.output << '\n';
}
} // namespace robot

int main(int argc, char** argv)
{
    try {
        robot::run(robot::options(argc, argv));
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "robot: " << error.what() << '\n';
        return 1;
    }
}
