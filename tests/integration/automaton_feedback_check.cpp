#include <symbolic/controllers/automaton_controller.hpp>
#include <symbolic/controllers/dense_policy_builder.hpp>
#include <symbolic/controllers/state_feedback_controller.hpp>
#include <symbolic/reachability/monotone.hpp>
#include <symbolic/sets/packed_state_set.hpp>
#include <symbolic/specifications/product_specification.hpp>
#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/synthesis/initial_domain.hpp>
#include <symbolic/synthesis/reachability_controller.hpp>
#include <symbolic/transitions/box_successor_cursor.hpp>
#include <symbolic/transitions/product_provider.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <variant>

namespace {

using namespace symbolic;

void check(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template<class T>
T value(Result<T> result)
{
    if (!result) {
        throw std::runtime_error(result.error().operation + " " + result.error().message);
    }
    return std::move(result).value();
}

template<class T>
bool has_error(const Result<T>& result, ErrorCode code)
{
    return !result && result.error().code == code;
}

PackedStateSet make_set(const PackedStateSet& universe, std::initializer_list<StateId> members)
{
    auto set = value(universe.make_empty());
    for (const auto state : members) {
        value(set.set(state, true));
    }
    return set;
}

constexpr AutomatonStateId initial{0}, prepared{1}, accepting{2}, rejecting{3};

DenseDfa make_task()
{
    const std::array table{
        initial, prepared, initial, rejecting,
        prepared, prepared, accepting, rejecting,
        accepting, accepting, accepting, accepting,
        rejecting, rejecting, rejecting, rejecting
    };
    return value(DenseDfa::create(4, 4, initial, table, std::array{accepting}, rejecting));
}

struct Labels {
    using Set = PackedStateSet;
    struct Workspace {
        unsigned classifications = 0;
    };
    const Set& physical;
    std::optional<CellLabelResult> broken_goal;

    std::uint64_t ordinary_state_count() const noexcept { return physical.ordinary_state_count(); }
    std::uint64_t alphabet_size() const noexcept { return 4; }
    bool compatible_with(const Set& set) const noexcept { return physical.compatible_with(set); }
    Result<Workspace> make_workspace() const { return Result<Workspace>::success({}); }

    Result<CellLabelResult> classify(StateId state, Workspace& workspace) const
    {
        check(state.value > 0 && state.value <= 5, "Labeler received an invalid physical state");
        ++workspace.classifications;
        if (state == StateId{3} && broken_goal) {
            return Result<CellLabelResult>::success(*broken_goal);
        }
        constexpr std::array<std::uint32_t, 5> symbols{1, 0, 2, 3, 2};
        return Result<CellLabelResult>::success(UniformCellLabel{LabelId{symbols[state.value - 1]}});
    }
};

struct PhysicalGraph {
    struct Workspace {
        std::span<const StateId> remaining;
    };

    std::uint64_t ordinary_state_count() const noexcept { return 5; }
    std::uint64_t command_count() const noexcept { return 2; }
    Result<Workspace> make_workspace() const { return Result<Workspace>::success({}); }

    Result<void> start(StateId state, CommandId command, Workspace& workspace) const
    {
        static constexpr std::array exit{outside_state};
        static constexpr std::array goal{StateId{3}};
        static constexpr std::array reject{StateId{4}};
        static constexpr std::array risk{StateId{3}, StateId{4}};
        static constexpr std::array progress{StateId{2}, StateId{3}};
        static constexpr std::array different_memories{StateId{3}, StateId{1}, outside_state};

        check(command.value >= 1 && command.value <= 2, "Physical provider received an invalid command");
        if (state == StateId{1}) {
            workspace.remaining = command == CommandId{1} ? std::span{risk} : std::span{progress};
        } else if (state == StateId{5}) {
            workspace.remaining = command == CommandId{1}
                ? std::span<const StateId>{different_memories}
                : std::span<const StateId>{};
        } else if ((state == StateId{2} || state == StateId{3}) && command == CommandId{1}) {
            workspace.remaining = goal;
        } else if (state == StateId{4} && command == CommandId{1}) {
            workspace.remaining = reject;
        } else {
            workspace.remaining = exit;
        }
        return Result<void>::success();
    }

    Result<std::optional<StateId>> next(Workspace& workspace) const
    {
        if (workspace.remaining.empty()) {
            return Result<std::optional<StateId>>::success(std::nullopt);
        }
        const auto state = workspace.remaining.front();
        workspace.remaining = workspace.remaining.subspan(1);
        return Result<std::optional<StateId>>::success(state);
    }
};

using Product = ProductTransitionProvider<PhysicalGraph, Labels, DenseDfa>;
static_assert(SuccessorProvider<Product>);

struct RuntimeBuffers {
    std::array<Real, 1> normalized{};
    std::array<CellIndex, 1> coordinates{};
    std::array<AxisBoundary, 1> boundaries{};
    std::array<Real, 1> command{99};

    QuantizationWorkspace workspace() noexcept
    {
        return {normalized, coordinates, boundaries};
    }
};

struct StubProductPolicy {
    using Set = PackedStateSet;
    const Set& domain;
    PolicyDecision decision;

    std::uint64_t ordinary_state_count() const noexcept { return domain.ordinary_state_count(); }
    std::uint64_t command_count() const noexcept { return 2; }
    const Set& winning_domain() const noexcept { return domain; }
    Result<PolicyDecision> query(StateId) const { return Result<PolicyDecision>::success(decision); }
};

void check_cursor(const PhysicalGraph& graph, const Labels& labels, const DenseDfa& automaton)
{
    const auto provider = value(Product::create(graph, labels, automaton, labels.physical));
    auto workspace = value(provider.make_workspace());
    check(has_error(provider.next(workspace), ErrorCode::invalid_argument),
          "A product cursor advanced before start");

    const auto encoded = value(provider.encoding().encode({StateId{5}, prepared}));
    value(provider.start(encoded, CommandId{1}, workspace));
    const std::array expected{StateId{13}, StateId{6}, outside_state};
    for (const auto state : expected) {
        check(value(provider.next(workspace)) == state,
              "Product traversal changed successor order or used the wrong DFA memory");
    }
    check(!value(provider.next(workspace)) && !value(provider.next(workspace)),
          "The product cursor did not stay exhausted");
    value(provider.start(outside_state, CommandId{2}, workspace));
    check(value(provider.next(workspace)) == outside_state && !value(provider.next(workspace)),
          "The product outside state was not absorbing");
    value(provider.start(encoded, CommandId{2}, workspace));
    check(!value(provider.next(workspace)), "An empty physical transition gained a successor");

    const auto copied = provider;
    value(provider.start(encoded, CommandId{1}, workspace));
    check(has_error(copied.next(workspace), ErrorCode::incompatible_configuration) &&
          value(provider.next(workspace)) == StateId{13},
          "A foreign workspace was accepted or mutated");
    check(has_error(provider.start(encoded, CommandId{0}, workspace), ErrorCode::invalid_identifier) &&
          has_error(provider.next(workspace), ErrorCode::invalid_argument),
          "A failed start left a usable product cursor");
}

void check_label_failures(const PhysicalGraph& graph, const PackedStateSet& physical, const DenseDfa& task)
{
    const std::array cases{
        std::pair{CellLabelResult{NonuniformCellLabel{}}, ErrorCode::unsupported_configuration},
        std::pair{CellLabelResult{UnresolvedCellLabel{}}, ErrorCode::numerical_failure},
        std::pair{CellLabelResult{UniformCellLabel{LabelId{4}}}, ErrorCode::internal_invariant_violation}
    };
    for (const auto& [classification, code] : cases) {
        const Labels labels{physical, classification};
        const auto provider = value(Product::create(graph, labels, task, physical));
        auto cursor = value(provider.make_workspace());
        auto labeling = value(labels.make_workspace());
        check(value(initialize_product_state(outside_state, provider.encoding(), labels, task, labeling)) ==
              outside_state && labeling.classifications == 0,
              "Physical outside initialization consumed a label");
        check(has_error(initialize_product_state(StateId{3}, provider.encoding(), labels, task, labeling), code),
              "Initialization hid or misreported a label failure");

        value(provider.start(StateId{2}, CommandId{1}, cursor));
        check(has_error(provider.next(cursor), code) &&
              has_error(provider.next(cursor), ErrorCode::invalid_argument),
              "A label failure was swallowed or failed to invalidate traversal");
        value(provider.start(outside_state, CommandId{1}, cursor));
        check(value(provider.next(cursor)) == outside_state,
              "The product cursor could not restart after a dependency failure");
    }
}

void check_runtime(
    const ProductStateSpace& encoding, const DenseDfa& task, const Labels& labels,
    const PackedStateSet& admissible, const DensePolicy& policy)
{
    const auto grid = value(UniformGrid::create(std::array{GridAxis{0, 5, 5}}));
    const Quantizer quantizer(grid);
    constexpr std::array<Real, 2> command_values{0.3, 0.6};
    const auto commands = value(CartesianCommandSet::create(std::array{ConstVectorView{command_values}}));
    RuntimeBuffers buffers;
    AutomatonControllerMemory memory;
    auto labeling = value(labels.make_workspace());
    const auto evaluate = [&](Real observation, const auto& selected_policy) {
        return evaluate_automaton_feedback(
            std::array{observation}, quantizer, labels, task, encoding, admissible, selected_policy,
            commands, memory, buffers.workspace(), labeling, buffers.command);
    };

    check(std::get<ApplyCommand>(value(evaluate(0.5, policy))).command == CommandId{2} &&
          buffers.command[0] == 0.6 && memory.automaton_state == prepared &&
          labeling.classifications == 1,
          "The first observation did not consume one label and choose a robust command");

    const auto classifications = labeling.classifications;
    check(std::get<OutsideWinningDomain>(value(evaluate(-0.5, policy))).reason ==
              OutsideReason::outside_physical_domain &&
          std::get<OutsideWinningDomain>(value(evaluate(4.5, policy))).reason ==
              OutsideReason::inadmissible &&
          labeling.classifications == classifications && memory.automaton_state == prepared &&
          buffers.command[0] == 0.6,
          "Physical admission did not precede label processing and task completion");
    check(std::get<OutsideWinningDomain>(value(evaluate(3.5, policy))).reason ==
              OutsideReason::automaton_rejected &&
          memory.automaton_state == prepared && !memory.completed && buffers.command[0] == 0.6,
          "DFA rejection was not distinguished or modified runtime state");

    check(std::get<ApplyCommand>(value(evaluate(1.5, policy))).command == CommandId{1} &&
          memory.automaton_state == prepared && buffers.command[0] == 0.3 &&
          labeling.classifications == classifications + 2,
          "A later observation did not consume one label using the previous memory");
    check(std::holds_alternative<TargetReached>(value(evaluate(2.5, policy))) &&
          memory.completed && memory.automaton_state == accepting && buffers.command[0] == 0.3,
          "Acceptance failed to commit memory or overwrote the command buffer");
    check(has_error(evaluate(2.5, policy), ErrorCode::invalid_argument),
          "A completed controller accepted another observation without reset");

    memory.reset();
    check(std::get<OutsideWinningDomain>(value(evaluate(2.5, policy))).reason ==
              OutsideReason::outside_winning_domain && !memory.automaton_state && !memory.completed,
          "Initial-domain rejection was confused with acceptance");
    for (const PolicyDecision& decision : std::array<PolicyDecision, 2>{
             TargetReached{}, ApplyCommand{CommandId{3}}
         }) {
        const StubProductPolicy broken{policy.winning_domain(), decision};
        check(has_error(evaluate(0.5, broken), ErrorCode::internal_invariant_violation) &&
              !memory.automaton_state && !memory.completed && buffers.command[0] == 0.3,
              "A malformed product policy committed failed progress");
    }

    auto static_builder = value(DensePolicyBuilder::create(labels.physical, 2));
    value(static_builder.record_command(StateId{1}, CommandId{2}));
    value(static_builder.mark_terminal(make_set(labels.physical, {StateId{3}})));
    const auto static_domain = make_set(labels.physical, {StateId{1}, StateId{3}});
    const auto static_policy = value(std::move(static_builder).finish(static_domain));
    const auto evaluate_static = [&](Real observation) {
        return evaluate_state_feedback(
            std::array{observation}, quantizer, static_policy, commands,
            buffers.workspace(), buffers.command);
    };
    check(std::get<ApplyCommand>(value(evaluate_static(0.5))).command == CommandId{2} &&
          buffers.command[0] == 0.6 &&
          std::holds_alternative<TargetReached>(value(evaluate_static(2.5))) &&
          std::get<OutsideWinningDomain>(value(evaluate_static(-1))).reason ==
              OutsideReason::outside_physical_domain &&
          buffers.command[0] == 0.6,
          "Stateless feedback did not decode only command decisions");
}

struct ConstantCommandModel {
    struct Workspace {};

    std::size_t state_dimension() const noexcept { return 1; }
    std::size_t command_dimension() const noexcept { return 1; }
    std::size_t disturbance_dimension() const noexcept { return 0; }
    Result<Workspace> make_workspace() const { return Result<Workspace>::success({}); }

    Result<void> evaluate_enclosed(
        ConstVectorView, ConstVectorView command, ConstVectorView, MutableBoxView output,
        Workspace&) const
    {
        output.lower[0] = output.upper[0] = command[0];
        return Result<void>::success();
    }
};

void check_certified_physical_provider(const Labels& labels, const DenseDfa& task,
                                       std::size_t cache_bytes)
{
    const auto grid = value(UniformGrid::create(std::array{GridAxis{0, 5, 5}}));
    constexpr std::array<Real, 1> command_values{2.0};
    const auto commands = value(CartesianCommandSet::create(std::array{ConstVectorView{command_values}}));
    const ConstantCommandModel model;
    const MonotoneEnclosure enclosure(model, AssumeComponentwiseMonotone{});
    using Enclosure = MonotoneEnclosure<ConstantCommandModel>;
    const auto transitions = value(OnDemandTransitions<Enclosure>::create(
        std::cref(grid), std::cref(commands), std::cref(enclosure), {}, cache_bytes));
    const BoxSuccessorCursor physical(transitions);
    auto original = value(physical.make_workspace());
    value(physical.start(StateId{1}, CommandId{1}, original));
    value(physical.start(StateId{1}, CommandId{1}, original));
    auto moved = std::move(original);
    const auto range = value(physical.next_range(moved));
    check(range && range->first == StateId{2} && range->last == StateId{3} &&
              !value(physical.next_range(moved)),
          "Moving a started cursor lost its successor ranges");
    check(!physical.start(StateId{6}, CommandId{1}, moved) && !physical.next_range(moved),
          "Failed start left the previous range traversal active");
    const auto product = value(ProductTransitionProvider<BoxSuccessorCursor<Enclosure>, Labels, DenseDfa>::create(
        physical, labels, task, labels.physical));
    auto cursor = value(product.make_workspace());

    // The exact image x+ = 2 touches cells 2 and 3. Their labels consume
    // the same source memory and lead to different automaton states.
    for (int query = 0; query < 2; ++query) {
        value(product.start(StateId{6}, CommandId{1}, cursor));
        check(value(product.next(cursor)) == StateId{7} &&
              value(product.next(cursor)) == StateId{13} && !value(product.next(cursor)),
              "The certified cursor dropped a closed-cell contact in the product");
    }
}

void check_synthesis_and_execution()
{
    const auto physical = value(PackedStateSet::create(5));
    const auto admissible = make_set(physical, {StateId{1}, StateId{2}, StateId{3}, StateId{4}});
    const PhysicalGraph graph;
    const Labels labels{physical, std::nullopt};
    const auto task = make_task();
    check_cursor(graph, labels, task);
    check_certified_physical_provider(labels, task, 0);
    check_certified_physical_provider(labels, task, 4096);
    check_label_failures(graph, physical, task);

    const auto provider = value(Product::create(graph, labels, task, physical));
    const auto& encoding = provider.encoding();
    const auto universe = value(PackedStateSet::create(encoding.ordinary_state_count()));
    const auto specification = value(make_product_specification(encoding, task, admissible, universe));
    for (std::uint32_t memory = 0; memory < 4; ++memory) {
        for (std::uint64_t cell = 1; cell <= 5; ++cell) {
            const auto product = value(encoding.encode({StateId{cell}, AutomatonStateId{memory}}));
            check(value(specification.admissible.contains(product)) == (cell != 5) &&
                  value(specification.target.contains(product)) == (cell != 5 && memory == accepting.value),
                  "Product construction misrepresented admissibility or acceptance");
        }
    }

    const auto predecessor = value(ExplicitPredecessor<Product>::create(std::cref(provider), std::cref(universe)));
    auto builder = value(DensePolicyBuilder::create(universe, graph.command_count()));
    const auto policy = value(synthesize_reachability_controller(
        predecessor, specification.target, specification.admissible, std::move(builder)));

    const auto expected_winning = make_set(universe,
        {StateId{6}, StateId{7}, StateId{8}, StateId{11}, StateId{12}, StateId{13}, StateId{14}});
    check(value(policy.winning_domain().equals(expected_winning)), "The product winning domain is incorrect");
    const auto initialized = value(compute_initial_domain(encoding, labels, task, admissible, policy.winning_domain()));
    const auto expected_initial = make_set(physical, {StateId{1}});
    check(value(initialized.equals(expected_initial)), "Initial states were not filtered by the initial label");

    check_runtime(encoding, task, labels, admissible, policy);
}

} // namespace

int main()
{
    try {
        check_synthesis_and_execution();
        std::cout << "Product synthesis and controller execution checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
