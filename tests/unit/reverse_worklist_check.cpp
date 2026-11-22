#include <symbolic/controllers/dense_policy_builder.hpp>
#include <symbolic/execution/openmp.hpp>
#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/synthesis/reachability.hpp>
#include <symbolic/synthesis/reachability_controller.hpp>
#include <symbolic/synthesis/safety_controller.hpp>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>

namespace {

using namespace symbolic;

constexpr std::size_t ample_budget = 1024 * 1024;

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template<class T>
T value(Result<T> result) {
    if (!result) {
        throw std::runtime_error(result.error().operation + " " + result.error().message);
    }
    return std::move(result).value();
}

constexpr std::uint64_t bit(unsigned state) {
    return std::uint64_t{1} << state;
}

template<std::size_t States>
struct Graph {
    struct Workspace {
        std::uint64_t successors{};
        bool fail{};
    };

    std::array<std::array<std::uint64_t, 2>, States + 1> transitions{};
    mutable std::array<std::array<std::size_t, 2>, States + 1> starts{};
    mutable std::size_t workspace_calls{};
    std::optional<std::pair<StateId, CommandId>> failed_query;
    bool fail_workspace = false;

    std::uint64_t ordinary_state_count() const noexcept { return States; }
    std::uint64_t command_count() const noexcept { return 2; }

    Result<Workspace> make_workspace() const {
        ++workspace_calls;
        if (fail_workspace) {
            return Result<Workspace>::failure({
                ErrorCode::backend_failure, "Graph::make_workspace", "Injected workspace failure"
            });
        }
        return Result<Workspace>::success({});
    }

    Result<void> start(StateId state, CommandId command, Workspace& workspace) const {
        check(state.value <= States && command.value >= 1 && command.value <= 2,
              "Queried an invalid state or command");
        const auto row = static_cast<std::size_t>(state.value);
        const auto column = static_cast<std::size_t>(command.value - 1);
        ++starts.at(row).at(column);
        workspace = {
            state == outside_state ? bit(0) : transitions.at(row).at(column),
            failed_query == std::pair{state, command}
        };
        return Result<void>::success();
    }

    Result<std::optional<StateId>> next(Workspace& workspace) const {
        using Return = Result<std::optional<StateId>>;
        if (workspace.fail) {
            return Return::failure(Error{
                ErrorCode::resource_exhausted, "Graph::next", "Injected provider failure"
            });
        }
        if (workspace.successors == 0) {
            return Return::success(std::nullopt);
        }
        const auto state = static_cast<std::uint64_t>(std::countr_zero(workspace.successors));
        workspace.successors &= workspace.successors - 1;
        return Return::success(StateId{state});
    }
};

PackedStateSet make_set(const PackedStateSet& universe, std::uint64_t mask) {
    auto set = value(universe.make_empty());
    while (mask != 0) {
        const auto state = static_cast<std::uint64_t>(std::countr_zero(mask));
        value(set.set(StateId{state}));
        mask &= mask - 1;
    }
    return set;
}

DensePolicyBuilder builder(const PackedStateSet& set) {
    return value(DensePolicyBuilder::create(set, 2));
}

template<std::size_t States>
auto bind(const Graph<States>& graph, const PackedStateSet& set) {
    return value(ExplicitPredecessor<Graph<States>>::create(
        std::cref(graph), std::cref(set)));
}

void check_same_policy(const DensePolicy& expected, const DensePolicy& actual) {
    check(value(expected.winning_domain().equals(actual.winning_domain())),
          "Winning domain differs from on-demand synthesis");
    for (std::uint64_t id = 0; id <= expected.ordinary_state_count(); ++id) {
        auto wanted = value(expected.query(StateId{id}));
        auto got = value(actual.query(StateId{id}));
        check(wanted.index() == got.index(), "Policy decision type differs");
        if (const auto* command = std::get_if<ApplyCommand>(&wanted)) {
            check(command->command == std::get<ApplyCommand>(got).command,
                  "Policy command differs from on-demand synthesis");
        }
    }
}

struct IdentityTransitions {
    using Workspace = std::optional<StateId>;

    std::uint64_t ordinary_state_count() const noexcept { return 194; }
    std::uint64_t command_count() const noexcept { return 1; }

    Result<Workspace> make_workspace() const {
        return Result<Workspace>::success(std::nullopt);
    }

    Result<void> start(StateId state, CommandId command, Workspace& workspace) const {
        check(state.value <= ordinary_state_count() && command == CommandId{1},
              "Packed predecessor queried an invalid identifier");
        workspace = state;
        return Result<void>::success();
    }

    Result<std::optional<StateId>> next(Workspace& workspace) const {
        return Result<std::optional<StateId>>::success(
            std::exchange(workspace, std::nullopt));
    }
};

void packed_predecessor_checks() {
    const IdentityTransitions transitions;
    const auto universe = value(PackedStateSet::create(transitions.ordinary_state_count()));
    const auto make_members = [&universe](std::initializer_list<std::uint64_t> states) {
        auto set = value(universe.make_empty());
        for (const auto state : states) {
            value(set.set(StateId{state}));
        }
        return set;
    };

    const auto target = make_members({0, 63, 64, 130, 194});
    const auto candidates = make_members({0, 63, 64, 65, 192, 194});
    const auto expected = make_members({0, 63, 64, 194});
    auto output = value(universe.make_empty());
    output.fill();

    const auto predecessor = value(ExplicitPredecessor<IdentityTransitions>::create(
        std::cref(transitions), std::cref(universe)));
    auto workspace = value(predecessor.make_workspace());
    value(predecessor.compute(target, candidates, output, workspace));
    check(value(output.equals(expected)),
          "Packed batched output retained stale bits or lost a word boundary");

    auto prefix = value(universe.make_empty());
    constexpr std::array accepted{StateId{0}, StateId{63}, StateId{64}, StateId{194}};
    std::size_t reported = 0;
    output.fill();
    value(predecessor.compute_with_witnesses(
        target, candidates, output, workspace, [&](StateId state, CommandId command) {
            check(state == accepted.at(reported++) && command == CommandId{1},
                  "Unexpected packed predecessor witness");
            value(prefix.set(state));
            check(value(output.equals(prefix)), "Callback did not see incremental output");
            return Result<void>::success();
        }));
    check(reported == accepted.size() && value(output.equals(expected)),
          "Packed witness traversal omitted an accepted state");
}

void reachability_checks() {
    const auto universe = value(PackedStateSet::create(6));
    const auto admissible = make_set(universe, bit(1) | bit(2) | bit(3) | bit(4) | bit(6));
    const auto target = make_set(universe, bit(0) | bit(1) | bit(2) | bit(5));
    Graph<6> graph;
    graph.transitions[3] = {bit(1) | bit(2), bit(1)};
    graph.transitions[4] = {bit(1) | bit(3), bit(0) | bit(4)};
    graph.transitions[6] = {bit(1) | bit(5), 0};

    const auto indexed = value(synthesize_reachability_controller_worklist(
        graph, target, admissible, builder(admissible), ample_budget));
    check(graph.workspace_calls == 1, "Indexed reachability rebuilt the index");
    for (unsigned state = 0; state <= 6; ++state) {
        const std::size_t expected = state == 3 || state == 4 || state == 6 ? 1 : 0;
        check(graph.starts[state] == std::array{expected, expected},
              "Reachability traversal visited the wrong pairs");
    }
    check(std::get<ApplyCommand>(value(indexed.query(StateId{3}))).command == CommandId{1},
          "The same-layer tie did not select the smallest command");
    check(std::get<ApplyCommand>(value(indexed.query(StateId{4}))).command == CommandId{1},
          "The command requiring a newly winning successor was missed");
    check(std::holds_alternative<OutsideWinningDomain>(value(indexed.query(StateId{6}))),
          "An empty or escaping transition made a state winning");

    const auto predecessor = bind(graph, admissible);
    const auto reference = value(synthesize_reachability_controller(
        predecessor, target, admissible, builder(admissible)));
    check_same_policy(reference, indexed);
    const auto domain = value(compute_reachability_domain(predecessor, target, admissible));
    const auto fused_domain = value(compute_reachability_domain(
        predecessor, target, admissible, ReachabilitySetUpdates::fused));
    check(value(fused_domain.equals(domain)) && value(domain.equals(reference.winning_domain())),
          "Fused reachability domain differs from separate updates");

    bool fell_back_after_indexing_started = false;
    for (std::size_t bytes = 0; bytes <= 512; ++bytes) {
        auto trial = graph;
        trial.workspace_calls = 0;
        const auto actual = value(synthesize_reachability_controller_worklist(
            trial, target, admissible, builder(admissible), bytes));
        check_same_policy(reference, actual);
        fell_back_after_indexing_started |= trial.workspace_calls == 2;
    }
    check(fell_back_after_indexing_started, "Late reachability fallback was not exercised");

    graph.failed_query = std::pair{StateId{3}, CommandId{2}};
    const auto failure = synthesize_reachability_controller_worklist(
        graph, target, admissible, builder(admissible), ample_budget);
    check(!failure && failure.error().code == ErrorCode::resource_exhausted
              && failure.error().message.find("state 3, command 2") != std::string::npos,
          "A provider error was treated as a worklist budget cutoff");
}

template<class Provider>
class WithoutWitnesses : private Provider {
public:
    explicit WithoutWitnesses(const Provider& provider) : Provider(provider) {}
    using Provider::Set;
    using Provider::Workspace;
    using Provider::command_count;
    using Provider::compatible_with;
    using Provider::compute;
    using Provider::find;
    using Provider::make_empty_set;
    using Provider::make_workspace;
    using Provider::ordinary_state_count;
};

void reachability_witness_checks() {
    const auto universe = value(PackedStateSet::create(2));
    const auto admissible = make_set(universe, bit(1) | bit(2));
    const auto target = make_set(universe, bit(1));
    Graph<2> graph;
    graph.transitions[2] = {bit(0), bit(1)};

    const auto predecessor = bind(graph, admissible);
    const auto witnessed = value(synthesize_reachability_controller(
        predecessor, target, admissible, builder(admissible)));
    check(graph.starts[1] == std::array<std::size_t, 2>{0, 0},
          "On-demand reachability queried a terminal state");
    check(graph.starts[2] == std::array<std::size_t, 2>{1, 1},
          "On-demand reachability repeated the witness search");
    check(std::get<ApplyCommand>(value(witnessed.query(StateId{2}))).command == CommandId{2},
          "On-demand reachability recorded the wrong command");

    graph.starts = {};
    const WithoutWitnesses plain(predecessor);
    const auto fallback = value(synthesize_reachability_controller(
        plain, target, admissible, builder(admissible)));
    check(graph.starts[2] == std::array<std::size_t, 2>{2, 2},
          "Fallback did not exercise both witness passes");
    check_same_policy(witnessed, fallback);
    check_same_policy(witnessed, value(synthesize_reachability_controller(
        plain, target, admissible, builder(admissible), ReachabilitySetUpdates::fused)));
}

void empty_safety_checks() {
    const auto empty = value(PackedStateSet::create(2));
    Graph<2> graph;
    graph.fail_workspace = true;
    const auto predecessor = bind(graph, empty);
    const auto domain = value(compute_safety_domain(predecessor, empty));
    const auto policy = value(synthesize_safety_controller(predecessor, empty, builder(empty)));
    check(value(domain.is_empty()) && value(policy.winning_domain().is_empty()) &&
              graph.workspace_calls == 0,
          "Empty safety synthesis requested a transition workspace");

    const auto nonempty = make_set(empty, bit(1));
    const auto failure = compute_safety_domain(predecessor, nonempty);
    check(!failure && failure.error().code == ErrorCode::backend_failure &&
              graph.workspace_calls == 1,
          "Nonempty safety synthesis ignored an unavailable workspace");
}

void safety_checks() {
    const auto universe = value(PackedStateSet::create(4));
    const auto safe = make_set(universe, bit(1) | bit(2) | bit(3) | bit(4));
    Graph<4> graph;
    graph.transitions[1] = {bit(3) | bit(4), bit(1)};
    graph.transitions[2] = {bit(2), 0};
    graph.transitions[3] = {bit(4), 0};
    graph.transitions[4] = {bit(0), 0};

    const auto predecessor = bind(graph, safe);
    const auto witnessed = value(synthesize_safety_controller(
        predecessor, safe, builder(safe)));
    check(graph.workspace_calls == 1, "Stable safety witnesses were queried again");
    check(graph.starts[4] == std::array<std::size_t, 2>{1, 1},
          "An eliminated safety candidate was queried again");
    check(std::get<ApplyCommand>(value(witnessed.query(StateId{1}))).command == CommandId{2},
          "Safety retained a provisional witness");
    const auto expected_domain = make_set(universe, bit(1) | bit(2));
    check(value(witnessed.winning_domain().equals(expected_domain)),
          "Unexpected converged safety domain");

    const auto expected_starts = graph.starts;
    graph.starts = {};
    graph.workspace_calls = 0;
    const auto reused = value(synthesize_safety_controller(
        predecessor, safe, builder(safe), SafetyWitnessStorage::reuse_builder));
    check_same_policy(witnessed, reused);
    check(graph.starts == expected_starts && graph.workspace_calls == 1,
          "Reusing builder storage changed the transition queries");

    graph.starts = {};
    graph.workspace_calls = 0;
    const auto pruned = value(synthesize_safety_controller(
        predecessor, safe, builder(safe), SafetySynthesisOptions{.prune_failed_commands = true}));
    check_same_policy(witnessed, pruned);
    check(graph.starts[1][0] + 1 == expected_starts[1][0] &&
              graph.starts[1][1] == expected_starts[1][1] && graph.workspace_calls == 1,
          "Safety pruning failed to skip a permanently invalid command");

    graph.starts = {};
    graph.workspace_calls = 0;
    const WithoutWitnesses plain(predecessor);
    const auto unsupported = synthesize_safety_controller(
        plain, safe, builder(safe), SafetyWitnessStorage::reuse_builder);
    check(!unsupported && unsupported.error().code == ErrorCode::unsupported_configuration,
          "Builder reuse silently fell back for a provider without witnesses");
    const auto unsupported_pruning = synthesize_safety_controller(
        plain, safe, builder(safe), SafetySynthesisOptions{.prune_failed_commands = true});
    check(!unsupported_pruning &&
              unsupported_pruning.error().code == ErrorCode::unsupported_configuration,
          "Safety command pruning silently fell back for an unsupported provider");
    const auto fallback = value(synthesize_safety_controller(plain, safe, builder(safe)));
    check(graph.workspace_calls == 2, "Fallback skipped final witness extraction");
    check_same_policy(witnessed, fallback);

    graph.starts = {};
    graph.workspace_calls = 0;
    const auto indexed = value(synthesize_safety_controller_worklist(
        graph, safe, builder(safe), ample_budget));
    check(graph.workspace_calls == 1, "Indexed safety rebuilt the index");
    for (std::size_t state = 1; state <= 4; ++state) {
        check(graph.starts[state] == std::array<std::size_t, 2>{1, 1},
              "Indexed safety did not start each eligible pair once");
    }
    check_same_policy(witnessed, indexed);

    bool fell_back_after_indexing_started = false;
    for (std::size_t bytes = 0; bytes <= 384; ++bytes) {
        auto trial = graph;
        trial.workspace_calls = 0;
        const auto actual = value(synthesize_safety_controller_worklist(
            trial, safe, builder(safe), bytes));
        check_same_policy(witnessed, actual);
        fell_back_after_indexing_started |= trial.workspace_calls == 2;
    }
    check(fell_back_after_indexing_started, "Late safety fallback was not exercised");
}

struct SparseChain {
    using Workspace = std::optional<StateId>;
    static constexpr StateId low{64}, middle{4096}, high{200003};
    std::optional<StateId> fail_at;

    std::uint64_t ordinary_state_count() const noexcept { return high.value; }
    std::uint64_t command_count() const noexcept { return 2; }
    Result<Workspace> make_workspace() const { return Result<Workspace>::success({}); }

    Result<void> start(StateId state, CommandId command, Workspace& workspace) const {
        if (state == fail_at) {
            return Result<void>::failure({
                ErrorCode::backend_failure, "SparseChain::start", "Injected index source failure."
            });
        }
        if (command == CommandId{1}) {
            if (state == high) {
                workspace = middle;
                return Result<void>::success();
            }
            if (state == middle || state == low) {
                workspace = low;
                return Result<void>::success();
            }
        }
        workspace = outside_state;
        return Result<void>::success();
    }

    Result<std::optional<StateId>> next(Workspace& workspace) const {
        return Result<std::optional<StateId>>::success(std::exchange(workspace, std::nullopt));
    }
};

void sparse_index_checks(PackedSetSimd simd) {
    const SparseChain graph{};
    auto admissible = value(PackedStateSet::create(graph.ordinary_state_count(), simd));
    auto target = value(admissible.make_empty());
    for (const auto state : {SparseChain::low, SparseChain::middle, SparseChain::high}) {
        value(admissible.set(state));
    }
    value(target.set(SparseChain::low));
    value(target.set(StateId{SparseChain::high.value - 1}));

    constexpr WorklistOptions full{4096, WorklistIndexing::full, false};
    constexpr WorklistOptions compact{4096, WorklistIndexing::admissible_only, false};
    const auto full_reach = synthesize_reachability_controller_worklist(
        graph, target, admissible, builder(admissible), full);
    const auto full_safety = synthesize_safety_controller_worklist(
        graph, admissible, builder(admissible), full);
    check(!full_reach && full_reach.error().code == ErrorCode::resource_exhausted &&
              !full_safety && full_safety.error().code == ErrorCode::resource_exhausted,
          "Strict worklist mode silently fell back when a full index exceeded the budget");

    const auto predecessor = value(ExplicitPredecessor<SparseChain>::create(
        std::cref(graph), std::cref(admissible)));
    const auto reference = value(synthesize_reachability_controller(
        predecessor, target, admissible, builder(admissible)));
    check_same_policy(reference, value(synthesize_reachability_controller_worklist(
        graph, target, admissible, builder(admissible), compact)));
    check_same_policy(reference, value(synthesize_reachability_controller(
        predecessor, target, admissible, builder(admissible), ReachabilitySetUpdates::fused)));

    const auto safe = value(synthesize_safety_controller(
        predecessor, admissible, builder(admissible)));
    check_same_policy(safe, value(synthesize_safety_controller_worklist(
        graph, admissible, builder(admissible), compact)));
    check_same_policy(safe, value(synthesize_safety_controller_worklist(
        graph, admissible, builder(admissible), WorklistOptions{1, WorklistIndexing::admissible_only})));
    const auto fused_domain = value(compute_reachability_domain(
        predecessor, target, admissible, ReachabilitySetUpdates::fused));
    check(value(fused_domain.equals(reference.winning_domain())),
          "Fused domain did not preserve the sparse reachability chain");

    constexpr WorklistOptions parallel{
        4096, WorklistIndexing::admissible_only, false, 3
    };
    if (!openmp_available()) {
        const auto unavailable = synthesize_safety_controller_worklist(
            graph, admissible, builder(admissible), parallel);
        check(!unavailable && unavailable.error().code == ErrorCode::unsupported_configuration,
              "A build without OpenMP accepted multiple index workers");
        return;
    }

    for (const auto layout : {WorklistIndexing::full, WorklistIndexing::admissible_only}) {
        const WorklistOptions indexed{8 * ample_budget, layout, false, 3};
        check_same_policy(reference, value(synthesize_reachability_controller_worklist(
            graph, target, admissible, builder(admissible), indexed)));
        check_same_policy(safe, value(synthesize_safety_controller_worklist(
            graph, admissible, builder(admissible), indexed)));
    }

    const auto worker_failure = synthesize_reachability_controller_worklist(
        SparseChain{SparseChain::high}, target, admissible, builder(admissible), parallel);
    check(!worker_failure && worker_failure.error().code == ErrorCode::backend_failure &&
              worker_failure.error().message.find("state 200003") != std::string::npos,
          "The parallel index lost the worker error or its physical state");
    const auto cutoff = synthesize_safety_controller_worklist(
        graph, admissible, builder(admissible),
        WorklistOptions{80, WorklistIndexing::admissible_only, false, 3});
    check(!cutoff && cutoff.error().code == ErrorCode::resource_exhausted,
          "The parallel index exceeded its shared budget");
}

void exhaustive_checks() {
    const auto universe = value(PackedStateSet::create(2));
    for (std::uint64_t encoding = 0; encoding < 4096; ++encoding) {
        Graph<2> graph;
        graph.transitions[1] = {encoding & 7, (encoding >> 3) & 7};
        graph.transitions[2] = {(encoding >> 6) & 7, encoding >> 9};
        for (std::uint64_t allowed = 0; allowed < 8; allowed += 2) {
            const auto admissible = make_set(universe, allowed);
            const auto predecessor = bind(graph, admissible);
            const auto safety = value(synthesize_safety_controller(
                predecessor, admissible, builder(admissible)));
            check_same_policy(safety, value(synthesize_safety_controller_worklist(
                graph, admissible, builder(admissible), ample_budget)));
            check_same_policy(safety, value(synthesize_safety_controller(
                predecessor, admissible, builder(admissible),
                SafetySynthesisOptions{SafetyWitnessStorage::reuse_builder, true})));
            check_same_policy(safety, value(synthesize_safety_controller_worklist(
                graph, admissible, builder(admissible),
                WorklistOptions{ample_budget, WorklistIndexing::admissible_only, false})));

            for (std::uint64_t goals = 0; goals < 8; ++goals) {
                const auto target = make_set(universe, goals);
                const auto reachability = value(synthesize_reachability_controller(
                    predecessor, target, admissible, builder(admissible)));
                check_same_policy(reachability, value(synthesize_reachability_controller_worklist(
                    graph, target, admissible, builder(admissible), ample_budget)));
                check_same_policy(reachability, value(synthesize_reachability_controller_worklist(
                    graph, target, admissible, builder(admissible),
                    WorklistOptions{ample_budget, WorklistIndexing::admissible_only, false})));
                check_same_policy(reachability, value(synthesize_reachability_controller(
                    predecessor, target, admissible, builder(admissible), ReachabilitySetUpdates::fused)));
            }
        }
    }
}

} // namespace

int main() {
    try {
        packed_predecessor_checks();
        reachability_checks();
        reachability_witness_checks();
        empty_safety_checks();
        safety_checks();
        sparse_index_checks(PackedSetSimd::off);
        if (openmp_available()) {
            sparse_index_checks(PackedSetSimd::openmp);
        }
        exhaustive_checks();
        std::cout << "Reverse worklist and safety witness checks passed"
                  << " (131,072 reachability cases and 16,384 safety cases)\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
