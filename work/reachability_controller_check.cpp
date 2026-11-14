#include <symbolic/synthesis/reachability_controller.hpp>
#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/controllers/dense_policy_builder.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

using namespace symbolic;
using Set = PackedStateSet;

// Test relation: states 0..6, commands 1..2.
// Unspecified ordinary-state transitions are empty.
class ReachTransitions {
public:
    struct Workspace {
        const ReachTransitions* owner = nullptr;
        const std::vector<StateId>* values = nullptr;
        std::size_t index = 0;
        bool active = false;
    };

    ReachTransitions() {
        table_[0][0] = {StateId{0}};
        table_[0][1] = {StateId{0}};
    }

    std::uint64_t ordinary_state_count() const noexcept {
        return 6;
    }

    std::uint64_t command_count() const noexcept {
        return 2;
    }

    const std::vector<StateId>& successors(
        std::uint64_t state,
        std::uint64_t command) const
    {
        if (state > 6 || command == 0 || command > 2) {
            throw std::runtime_error("Invalid test query");
        }

        return table_[static_cast<std::size_t>(state)]
                     [static_cast<std::size_t>(command - 1)];
    }

    void set(
        std::uint64_t state,
        std::uint64_t command,
        std::initializer_list<std::uint64_t> successors)
    {
        if (state == 0 || state > 6 || command == 0 || command > 2) {
            throw std::runtime_error("Invalid test transition");
        }

        std::vector<StateId> values;

        for (auto id : successors) {
            if (id > 6) {
                throw std::runtime_error("Invalid test successor");
            }

            values.push_back(StateId{id});
        }

        table_[static_cast<std::size_t>(state)]
              [static_cast<std::size_t>(command - 1)] = std::move(values);
    }

    Result<Workspace> make_workspace() const {
        ++workspace_calls;

        if (fail_workspace) {
            return Result<Workspace>::failure(Error{
                ErrorCode::backend_failure,
                "ReachTransitions::make_workspace",
                "Injected setup failure"
            });
        }

        return Result<Workspace>::success(Workspace{this});
    }

    Result<void> start(
        StateId state,
        CommandId command,
        Workspace& workspace) const
    {
        workspace.active = false;

        if (workspace.owner != this) {
            return Result<void>::failure(Error{
                ErrorCode::incompatible_configuration,
                "ReachTransitions::start",
                "Wrong workspace"
            });
        }

        if (state.value > 6 || command.value == 0 || command.value > 2) {
            return Result<void>::failure(Error{
                ErrorCode::invalid_identifier,
                "ReachTransitions::start",
                "Invalid identifier"
            });
        }

        workspace.values = &successors(state.value, command.value);
        workspace.index = 0;
        workspace.active = true;

        return Result<void>::success();
    }

    Result<std::optional<StateId>> next(Workspace& workspace) const {
        using Return = Result<std::optional<StateId>>;

        if (workspace.owner != this) {
            return Return::failure(Error{
                ErrorCode::incompatible_configuration,
                "ReachTransitions::next",
                "Wrong workspace"
            });
        }

        if (!workspace.active) {
            return Return::failure(Error{
                ErrorCode::invalid_argument,
                "ReachTransitions::next",
                "Inactive cursor"
            });
        }

        if (fail_next) {
            workspace.active = false;

            return Return::failure(Error{
                ErrorCode::backend_failure,
                "ReachTransitions::next",
                "Injected traversal failure"
            });
        }

        if (workspace.index == workspace.values->size()) {
            return Return::success(std::nullopt);
        }

        return Return::success(
            (*workspace.values)[workspace.index++]);
    }

    bool fail_workspace = false;
    bool fail_next = false;
    mutable std::uint64_t workspace_calls = 0;

private:
    std::array<std::array<std::vector<StateId>, 2>, 7> table_{};
};

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template<class T>
T value(Result<T> result) {
    if (!result) {
        throw std::runtime_error(
            result.error().operation + ": " + result.error().message);
    }

    return std::move(result).value();
}

void success(Result<void> result) {
    if (!result) {
        throw std::runtime_error(
            result.error().operation + ": " + result.error().message);
    }
}

template<class T>
void expect_error(Result<T> result, ErrorCode expected) {
    check(!result.has_value(), "Expected failure");
    check(result.error().code == expected, "Incorrect error code");
}

using Pred = ExplicitPredecessor<ReachTransitions>;

Pred bind(const ReachTransitions& transitions, const Set& reference) {
    return value(Pred::create(
        std::cref(transitions),
        std::cref(reference)));
}

Result<DensePolicy> make_policy(
    const ReachTransitions& transitions,
    const Set& target,
    const Set& admissible)
{
    auto provider = bind(transitions, admissible);
    auto builder = value(DensePolicyBuilder::create(admissible, 2));

    return synthesize_reachability_controller(
        provider, target, admissible, std::move(builder));
}

Set all_admissible() {
    auto result = value(Set::create(6));

    for (std::uint64_t state = 1; state <= 6; ++state) {
        success(result.set(StateId{state}));
    }

    return result;
}

void setup(ReachTransitions& graph) {
    graph.set(1, 1, {1});      // Self-loop: no progress.
    graph.set(1, 2, {2, 3});  // Both successors must have lower rank.

    graph.set(2, 1, {3});     // Same-layer cycle.
    graph.set(2, 2, {5});

    graph.set(3, 1, {2});     // Same-layer cycle.
    graph.set(3, 2, {5});

    graph.set(5, 1, {0});     // Arrival terminates the objective.
    graph.set(6, 1, {1});

    // State 4 has empty transitions and remains losing.
}

void verify_progress(
    const DensePolicy& policy,
    const ReachTransitions& graph)
{
    // Discovery layers: {5}, then {2,3}, then {1}, then {6}.
    // -1 denotes a losing state.
    const std::array<int, 7> rank{-1, 2, 1, 1, -1, 0, 3};

    for (std::uint64_t state = 0; state <= 6; ++state) {
        const auto r = rank[static_cast<std::size_t>(state)];

        check(
            value(policy.winning_domain().contains(StateId{state}))
                == (r >= 0),
            "Incorrect winning domain");

        auto decision = value(policy.query(StateId{state}));

        if (r < 0) {
            check(
                std::holds_alternative<OutsideWinningDomain>(decision),
                "Losing state has a decision");
        }
        else if (r == 0) {
            check(
                std::holds_alternative<TargetReached>(decision),
                "Target must terminate");
        }
        else {
            check(
                std::holds_alternative<ApplyCommand>(decision),
                "Expected a progress command");

            const auto command =
                std::get<ApplyCommand>(decision).command.value;

            const auto& next = graph.successors(state, command);

            check(!next.empty(), "An empty transition was accepted");

            for (auto successor : next) {
                const auto lower =
                    rank[static_cast<std::size_t>(successor.value)];

                check(
                    lower >= 0 && lower < r,
                    "Command does not strictly decrease discovery rank");
            }
        }
    }
}

void progress_checks() {
    auto admissible = all_admissible();
    auto target = value(admissible.make_empty());
    success(target.set(StateId{5}));

    Set original_target(target);
    Set original_admissible(admissible);

    ReachTransitions graph;
    setup(graph);

    auto policy = value(make_policy(graph, target, admissible));

    verify_progress(policy, graph);

    check(
        value(target.equals(original_target))
            && value(admissible.equals(original_admissible)),
        "Inputs were modified");

    expect_error(
        policy.query(StateId{7}),
        ErrorCode::invalid_identifier);

    // Targets outside admissible, including state zero, are ignored.
    Set trimmed(admissible);
    Set extra_targets(target);

    success(trimmed.set(StateId{4}, false));
    success(extra_targets.set(StateId{4}));
    success(extra_targets.set(outside_state));

    auto restricted = value(
        make_policy(graph, extra_targets, trimmed));

    verify_progress(restricted, graph);

    target.clear();
    admissible.clear();

    // The completed policy owns its data.
    verify_progress(policy, graph);
}

void special_cases() {
    {
        auto admissible = all_admissible();
        auto target = value(admissible.make_empty());

        success(admissible.set(StateId{5}, false));
        success(target.set(StateId{5}));
        success(target.set(outside_state));

        ReachTransitions graph;
        graph.fail_workspace = true;

        auto policy = value(make_policy(graph, target, admissible));

        check(
            value(policy.winning_domain().is_empty()),
            "Empty effective target must give an empty policy");

        check(
            graph.workspace_calls == 0,
            "Empty target queried transitions");
    }

    {
        auto admissible = all_admissible();

        ReachTransitions graph;
        graph.fail_workspace = true;

        auto policy = value(
            make_policy(graph, admissible, admissible));

        check(
            graph.workspace_calls == 0,
            "All-terminal objective queried transitions");

        for (std::uint64_t state = 1; state <= 6; ++state) {
            check(
                std::holds_alternative<TargetReached>(
                    value(policy.query(StateId{state}))),
                "Initial target did not terminate");
        }
    }

    {
        auto admissible = value(Set::create(6));
        success(admissible.set(StateId{1}));
        success(admissible.set(StateId{5}));

        auto target = value(admissible.make_empty());
        success(target.set(StateId{5}));

        ReachTransitions graph;
        graph.set(1, 1, {2});
        graph.set(2, 1, {5});

        auto policy = value(make_policy(graph, target, admissible));

        for (std::uint64_t state = 0; state <= 6; ++state) {
            check(
                value(policy.winning_domain().contains(StateId{state}))
                    == (state == 5),
                "Policy passed through an inadmissible state");
        }
    }
}

void error_checks() {
    auto admissible = all_admissible();
    auto target = value(admissible.make_empty());
    success(target.set(StateId{5}));

    ReachTransitions graph;
    setup(graph);

    auto provider = bind(graph, admissible);

    {
        Set invalid(admissible);
        success(invalid.set(outside_state));

        auto builder = value(
            DensePolicyBuilder::create(admissible, 2));

        expect_error(
            synthesize_reachability_controller(
                provider, target, invalid, std::move(builder)),
            ErrorCode::invalid_argument);
    }

    {
        auto other = value(Set::create(6));
        auto builder = value(
            DensePolicyBuilder::create(admissible, 2));

        expect_error(
            synthesize_reachability_controller(
                provider, other, admissible, std::move(builder)),
            ErrorCode::incompatible_configuration);
    }

    {
        auto other = value(Set::create(6));
        auto builder = value(DensePolicyBuilder::create(other, 2));

        expect_error(
            synthesize_reachability_controller(
                provider, target, admissible, std::move(builder)),
            ErrorCode::incompatible_configuration);
    }

    {
        auto builder = value(
            DensePolicyBuilder::create(admissible, 1));

        expect_error(
            synthesize_reachability_controller(
                provider, target, admissible, std::move(builder)),
            ErrorCode::incompatible_configuration);
    }

    {
        auto builder = value(
            DensePolicyBuilder::create(admissible, 2));

        success(builder.record_command(StateId{1}, CommandId{1}));

        expect_error(
            synthesize_reachability_controller(
                provider, target, admissible, std::move(builder)),
            ErrorCode::invalid_argument);
    }

    for (int mode = 0; mode < 2; ++mode) {
        ReachTransitions failing;
        setup(failing);

        failing.fail_workspace = mode == 0;
        failing.fail_next = mode == 1;

        expect_error(
            make_policy(failing, target, admissible),
            ErrorCode::backend_failure);
    }
}

int main() {
    try {
        progress_checks();
        special_cases();
        error_checks();

        auto detached = [] {
            auto admissible = all_admissible();
            auto target = value(admissible.make_empty());
            success(target.set(StateId{5}));

            ReachTransitions graph;
            setup(graph);

            return value(make_policy(graph, target, admissible));
        }();

        auto command = value(detached.query(StateId{1}));

        check(
            std::get<ApplyCommand>(command).command.value == 2,
            "Policy borrowed destroyed inputs");

        std::cout << "All reachability controller checks passed\n";
        return 0;
    }
    catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}