#include <symbolic/synthesis/safety_controller.hpp>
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

// Test relation: states 0..3 and commands 1..2.
// Unspecified ordinary-state transitions are empty.
class TestTransitions {
public:
    struct Workspace {
        const TestTransitions* owner = nullptr;
        const std::vector<StateId>* successors = nullptr;
        std::size_t index = 0;
        bool active = false;
    };

    TestTransitions() {
        table_[0][0] = {StateId{0}};
        table_[0][1] = {StateId{0}};
    }

    std::uint64_t ordinary_state_count() const noexcept {
        return 3;
    }

    std::uint64_t command_count() const noexcept {
        return 2;
    }

    void set(
        std::uint64_t state,
        std::uint64_t command,
        std::initializer_list<std::uint64_t> successors)
    {
        if (state == 0 || state > 3 || command == 0 || command > 2) {
            throw std::runtime_error("Invalid test transition identifier");
        }

        for (auto id : successors) {
            if (id > 3) {
                throw std::runtime_error("Invalid test successor");
            }
        }

        auto& destination =
            table_[static_cast<std::size_t>(state)]
                  [static_cast<std::size_t>(command - 1)];

        destination.clear();

        for (auto id : successors) {
            destination.push_back(StateId{id});
        }
    }

    Result<Workspace> make_workspace() const {
        if (fail_workspace) {
            return Result<Workspace>::failure(Error{
                ErrorCode::backend_failure,
                "TestTransitions::make_workspace",
                "Injected workspace failure"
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
                "TestTransitions::start",
                "Wrong workspace owner"
            });
        }

        if (state.value > 3 || command.value == 0 || command.value > 2) {
            return Result<void>::failure(Error{
                ErrorCode::invalid_identifier,
                "TestTransitions::start",
                "Invalid query identifier"
            });
        }

        workspace.successors =
            &table_[static_cast<std::size_t>(state.value)]
                   [static_cast<std::size_t>(command.value - 1)];

        workspace.index = 0;
        workspace.active = true;

        return Result<void>::success();
    }

    Result<std::optional<StateId>> next(Workspace& workspace) const {
        using Return = Result<std::optional<StateId>>;

        if (workspace.owner != this) {
            return Return::failure(Error{
                ErrorCode::incompatible_configuration,
                "TestTransitions::next",
                "Wrong workspace owner"
            });
        }

        if (!workspace.active) {
            return Return::failure(Error{
                ErrorCode::invalid_argument,
                "TestTransitions::next",
                "Inactive cursor"
            });
        }

        if (fail_next) {
            workspace.active = false;

            return Return::failure(Error{
                ErrorCode::backend_failure,
                "TestTransitions::next",
                "Injected traversal failure"
            });
        }

        if (workspace.index == workspace.successors->size()) {
            return Return::success(std::nullopt);
        }

        return Return::success(
            (*workspace.successors)[workspace.index++]);
    }

    bool fail_workspace = false;
    bool fail_next = false;

private:
    std::array<std::array<std::vector<StateId>, 2>, 4> table_{};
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
void expect_error(Result<T> result, ErrorCode code) {
    check(!result.has_value(), "Expected an error");
    check(result.error().code == code, "Incorrect error code");
}

void expect_command(
    const DensePolicy& policy,
    std::uint64_t state,
    std::uint64_t command)
{
    auto decision = value(policy.query(StateId{state}));

    check(
        std::holds_alternative<ApplyCommand>(decision),
        "Expected ApplyCommand");

    check(
        std::get<ApplyCommand>(decision).command.value == command,
        "Incorrect command");
}

void expect_outside(const DensePolicy& policy, std::uint64_t state) {
    auto decision = value(policy.query(StateId{state}));

    check(
        std::holds_alternative<OutsideWinningDomain>(decision),
        "Expected OutsideWinningDomain");
}

using Pred = ExplicitPredecessor<TestTransitions>;

Pred bind(const TestTransitions& transitions, const Set& reference) {
    return value(Pred::create(
        std::cref(transitions),
        std::cref(reference)));
}

Result<DensePolicy> make_policy(
    const TestTransitions& transitions,
    const Set& safe)
{
    auto provider = bind(transitions, safe);

    auto builder = value(
        DensePolicyBuilder::create(safe, transitions.command_count()));

    return synthesize_safety_controller(
        provider, safe, std::move(builder));
}

Set all_safe() {
    auto safe = value(Set::create(3));

    for (std::uint64_t id = 1; id <= 3; ++id) {
        success(safe.set(StateId{id}));
    }

    return safe;
}

void winning_policy_checks() {
    auto safe = all_safe();
    Set original(safe);

    TestTransitions transitions;

    // Command 1 at state 1 has a possible exit and must be rejected.
    transitions.set(1, 1, {1, 0});
    transitions.set(1, 2, {2});
    transitions.set(2, 1, {2});
    transitions.set(3, 1, {0});

    auto policy = value(make_policy(transitions, safe));

    check(policy.ordinary_state_count() == 3, "Incorrect state count");
    check(policy.command_count() == 2, "Incorrect command count");

    // The maximal safety winning domain is exactly {1,2}.
    for (std::uint64_t id = 0; id <= 3; ++id) {
        check(
            value(policy.winning_domain().contains(StateId{id}))
                == (id == 1 || id == 2),
            "Expected winning domain {1,2}");
    }

    expect_command(policy, 1, 2);
    expect_command(policy, 2, 1);
    expect_outside(policy, 0);
    expect_outside(policy, 3);

    expect_error(
        policy.query(StateId{4}),
        ErrorCode::invalid_identifier);

    check(
        value(safe.equals(original)),
        "Synthesis modified the safety set");

    safe.clear();
    expect_command(policy, 1, 2);
}

void empty_domain_checks() {
    for (int test = 0; test < 3; ++test) {
        auto safe = all_safe();
        TestTransitions transitions;

        if (test == 0) {
            // Remove 3, then 2, then 1 over successive iterations.
            transitions.set(1, 1, {2});
            transitions.set(2, 1, {3});
            transitions.set(3, 1, {0});
        }
        else if (test == 1) {
            // All ordinary transitions are empty.
        }
        else {
            transitions.set(1, 1, {1});
            safe.clear();
        }

        auto policy = value(make_policy(transitions, safe));

        check(
            value(policy.winning_domain().is_empty()),
            "Expected an empty winning domain");

        for (std::uint64_t id = 0; id <= 3; ++id) {
            expect_outside(policy, id);
        }
    }
}

void validation_checks() {
    auto safe = all_safe();
    TestTransitions transitions;
    auto provider = bind(transitions, safe);

    // Safety specifications must exclude state zero.
    {
        Set invalid(safe);
        success(invalid.set(outside_state));

        auto builder = value(DensePolicyBuilder::create(safe, 2));

        expect_error(
            synthesize_safety_controller(
                provider, invalid, std::move(builder)),
            ErrorCode::invalid_argument);
    }

    // The builder must initially contain no decisions.
    {
        auto builder = value(DensePolicyBuilder::create(safe, 2));
        success(builder.record_command(StateId{1}, CommandId{1}));

        expect_error(
            synthesize_safety_controller(
                provider, safe, std::move(builder)),
            ErrorCode::invalid_argument);
    }

    // Equal counts do not establish universe compatibility.
    {
        auto other_universe = value(Set::create(3));
        auto builder = value(
            DensePolicyBuilder::create(other_universe, 2));

        expect_error(
            synthesize_safety_controller(
                provider, safe, std::move(builder)),
            ErrorCode::incompatible_configuration);
    }

    // Provider and builder command counts must agree.
    {
        auto builder = value(DensePolicyBuilder::create(safe, 1));

        expect_error(
            synthesize_safety_controller(
                provider, safe, std::move(builder)),
            ErrorCode::incompatible_configuration);
    }

    // Dependency failures must remain errors.
    for (int test = 0; test < 2; ++test) {
        TestTransitions failing;
        failing.set(1, 1, {1});
        failing.fail_workspace = test == 0;
        failing.fail_next = test == 1;

        expect_error(
            make_policy(failing, safe),
            ErrorCode::backend_failure);
    }
}

int main() {
    try {
        winning_policy_checks();
        empty_domain_checks();
        validation_checks();

        // The policy must survive destruction of synthesis inputs.
        auto detached = [] {
            auto safe = value(Set::create(3));
            success(safe.set(StateId{1}));

            TestTransitions transitions;
            transitions.set(1, 1, {1});

            return value(make_policy(transitions, safe));
        }();

        expect_command(detached, 1, 1);

        std::cout << "All safety controller checks passed\n";
        return 0;
    }
    catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}