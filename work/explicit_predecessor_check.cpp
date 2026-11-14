#include <symbolic/synthesis/explicit_predecessor.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// Test-only successor provider with configurable transitions and failures.
class MockTransitions {
public:
    using Key = std::pair<std::uint64_t, std::uint64_t>;

    class Workspace {
    public:
        Workspace(const Workspace&) = delete;
        Workspace& operator=(const Workspace&) = delete;
        Workspace(Workspace&&) = default;
        Workspace& operator=(Workspace&&) = delete;

    private:
        friend class MockTransitions;

        explicit Workspace(const MockTransitions* owner)
            : owner_(owner) {}

        const MockTransitions* owner_;
        std::span<const symbolic::StateId> successors_{};
        std::size_t position_ = 0;
        Key query_{};
        bool active_ = false;
    };

    MockTransitions(std::uint64_t states, std::uint64_t commands)
        : states_(states), commands_(commands) {}

    std::uint64_t ordinary_state_count() const noexcept {
        return states_;
    }

    std::uint64_t command_count() const noexcept {
        return commands_;
    }

    void set(
        std::uint64_t state,
        std::uint64_t command,
        std::initializer_list<std::uint64_t> successors)
    {
        std::vector<symbolic::StateId> values;

        for (auto id : successors) {
            values.push_back(symbolic::StateId{id});
        }

        table_[Key{state, command}] = std::move(values);
    }

    void set_mask(
        std::uint64_t state,
        std::uint64_t command,
        std::uint64_t mask)
    {
        if (states_ >= 64) {
            throw std::runtime_error("Mask helper requires a small universe");
        }

        std::vector<symbolic::StateId> values;

        for (std::uint64_t id = 0; id <= states_; ++id) {
            if ((mask & (std::uint64_t{1} << id)) != 0) {
                values.push_back(symbolic::StateId{id});
            }
        }

        table_[Key{state, command}] = std::move(values);
    }

    symbolic::Result<Workspace> make_workspace() const {
        if (fail_workspace) {
            return symbolic::Result<Workspace>::failure(symbolic::Error{
                symbolic::ErrorCode::backend_failure,
                "MockTransitions::make_workspace",
                "Injected workspace failure"
            });
        }

        return symbolic::Result<Workspace>::success(Workspace(this));
    }

    symbolic::Result<void> start(
        symbolic::StateId state,
        symbolic::CommandId command,
        Workspace& workspace) const
    {
        ++start_calls;

        if (workspace.owner_ != this) {
            return symbolic::Result<void>::failure(symbolic::Error{
                symbolic::ErrorCode::incompatible_configuration,
                "MockTransitions::start",
                "Wrong workspace owner"
            });
        }

        workspace.active_ = false;

        if (state.value > states_
            || command.value == 0
            || command.value > commands_) {
            return symbolic::Result<void>::failure(symbolic::Error{
                symbolic::ErrorCode::invalid_identifier,
                "MockTransitions::start",
                "Invalid query identifier"
            });
        }

        const Key key{state.value, command.value};

        if (fail_start && *fail_start == key) {
            return symbolic::Result<void>::failure(symbolic::Error{
                symbolic::ErrorCode::backend_failure,
                "MockTransitions::start",
                "Injected start failure"
            });
        }

        workspace.position_ = 0;
        workspace.query_ = key;
        workspace.successors_ = {};

        if (state.value == 0) {
            workspace.successors_ = outside_;
        }
        else {
            auto found = table_.find(key);

            if (found != table_.end()) {
                workspace.successors_ = found->second;
            }
        }

        workspace.active_ = true;
        return symbolic::Result<void>::success();
    }

    symbolic::Result<std::optional<symbolic::StateId>> next(
        Workspace& workspace) const
    {
        using Return =
            symbolic::Result<std::optional<symbolic::StateId>>;

        ++next_calls;

        if (workspace.owner_ != this) {
            return Return::failure(symbolic::Error{
                symbolic::ErrorCode::incompatible_configuration,
                "MockTransitions::next",
                "Wrong workspace owner"
            });
        }

        if (!workspace.active_) {
            return Return::failure(symbolic::Error{
                symbolic::ErrorCode::invalid_argument,
                "MockTransitions::next",
                "Inactive cursor"
            });
        }

        if (fail_next
            && *fail_next == workspace.query_
            && workspace.position_ == fail_after) {
            workspace.active_ = false;

            return Return::failure(symbolic::Error{
                symbolic::ErrorCode::backend_failure,
                "MockTransitions::next",
                "Injected next failure"
            });
        }

        if (workspace.position_ == workspace.successors_.size()) {
            return Return::success(std::nullopt);
        }

        return Return::success(
            workspace.successors_[workspace.position_++]);
    }

    bool fail_workspace = false;
    std::optional<Key> fail_start;
    std::optional<Key> fail_next;
    std::size_t fail_after = 0;

    mutable std::uint64_t start_calls = 0;
    mutable std::uint64_t next_calls = 0;

private:
    std::uint64_t states_;
    std::uint64_t commands_;
    std::map<Key, std::vector<symbolic::StateId>> table_;
    std::array<symbolic::StateId, 1> outside_{{{0}}};
};

using namespace symbolic;
using Set = PackedStateSet;
using Pred = ExplicitPredecessor<MockTransitions>;

static_assert(SuccessorProvider<MockTransitions>);
static_assert(PredecessorProvider<Pred>);
static_assert(CommandWitnessProvider<Pred>);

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
Error expect_error(Result<T> result, ErrorCode expected) {
    check(!result.has_value(), "Expected failure");
    check(result.error().code == expected, "Incorrect error code");

    return std::move(result).error();
}

Set empty(const Set& set) {
    return value(set.make_empty());
}

Pred bind(const MockTransitions& transitions, const Set& universe) {
    return value(Pred::create(
        std::cref(transitions),
        std::cref(universe)));
}

// These two helpers are used only for small universes.
void fill_mask(Set& set, std::uint64_t mask) {
    check(set.ordinary_state_count() < 64, "Mask universe too large");
    set.clear();

    for (std::uint64_t id = 0; id <= set.ordinary_state_count(); ++id) {
        if ((mask & (std::uint64_t{1} << id)) != 0) {
            success(set.set(StateId{id}));
        }
    }
}

void expect_mask(const Set& set, std::uint64_t mask) {
    check(set.ordinary_state_count() < 64, "Mask universe too large");

    for (std::uint64_t id = 0; id <= set.ordinary_state_count(); ++id) {
        check(
            value(set.contains(StateId{id}))
                == ((mask & (std::uint64_t{1} << id)) != 0),
            "Incorrect set membership");
    }
}

void expect_witness(
    const Pred& pred,
    Pred::Workspace& workspace,
    const Set& target,
    std::uint64_t state,
    std::uint64_t command)
{
    auto found = value(pred.find(StateId{state}, target, workspace));

    check(
        found.has_value() == (command != 0),
        "Incorrect witness existence");

    if (found) {
        check(found->value == command, "Incorrect smallest witness");
    }
}

void focused_checks() {
    auto universe = value(Set::create(4));

    MockTransitions transitions(4, 2);
    transitions.set(1, 1, {2, 3});
    transitions.set(1, 2, {2});
    transitions.set(3, 1, {0});
    transitions.set(3, 2, {3});
    transitions.set(4, 1, {1});
    transitions.set(4, 2, {4});

    auto pred = bind(transitions, universe);
    auto workspace = value(pred.make_workspace());

    auto target = empty(universe);
    auto candidates = empty(universe);
    auto output = empty(universe);

    fill_mask(target, 12); // {2,3}

    expect_witness(pred, workspace, target, 1, 1);
    expect_witness(pred, workspace, target, 2, 0); // Empty transitions.
    expect_witness(pred, workspace, target, 3, 2);
    expect_witness(pred, workspace, target, 4, 0);
    expect_witness(pred, workspace, target, 0, 0);

    candidates.fill();
    output.fill();

    success(pred.compute(target, candidates, output, workspace));
    expect_mask(output, 10); // {1,3}

    // Target and candidates may be the same object.
    success(pred.compute(target, target, output, workspace));
    expect_mask(output, 8); // {3}

    // One favorable successor is insufficient.
    fill_mask(target, 4); // {2}
    expect_witness(pred, workspace, target, 1, 2);

    // Candidates restrict source states, not successor states.
    fill_mask(candidates, 2); // {1}
    success(pred.compute(target, candidates, output, workspace));
    expect_mask(output, 2);

    target.clear();
    expect_witness(pred, workspace, target, 2, 0);
    success(pred.compute(target, candidates, output, workspace));
    expect_mask(output, 0);

    // Outside state is absorbing and its membership is explicit.
    fill_mask(target, 1); // {0}
    expect_witness(pred, workspace, target, 0, 1);
    fill_mask(candidates, 1);
    success(pred.compute(target, candidates, output, workspace));
    expect_mask(output, 1);

    expect_error(
        pred.find(StateId{5}, target, workspace),
        ErrorCode::invalid_identifier);

    expect_error(
        pred.find(
            StateId{std::numeric_limits<std::uint64_t>::max()},
            target,
            workspace),
        ErrorCode::invalid_identifier);

    auto incompatible = value(Set::create(4));

    expect_error(
        pred.find(StateId{1}, incompatible, workspace),
        ErrorCode::incompatible_configuration);

    MockTransitions other(4, 2);
    auto other_pred = bind(other, universe);
    auto wrong_workspace = value(other_pred.make_workspace());

    expect_error(
        pred.find(StateId{1}, target, wrong_workspace),
        ErrorCode::incompatible_configuration);

    // Copies sharing the same transition provider can share workspace.
    Pred copied(pred);
    expect_witness(copied, workspace, target, 0, 1);

    // Workspace compatibility depends on the underlying provider instance.
    auto separate_pred = bind(transitions, incompatible);
    success(incompatible.set(outside_state));
    expect_witness(separate_pred, workspace, incompatible, 0, 1);

    output.fill();
    Set snapshot(output);

    expect_error(
        pred.compute(incompatible, candidates, output, workspace),
        ErrorCode::incompatible_configuration);
    check(value(output.equals(snapshot)), "Validation changed output");

    expect_error(
        pred.compute(target, incompatible, output, workspace),
        ErrorCode::incompatible_configuration);
    check(value(output.equals(snapshot)), "Validation changed output");

    expect_error(
        pred.compute(target, candidates, output, wrong_workspace),
        ErrorCode::incompatible_configuration);
    check(value(output.equals(snapshot)), "Validation changed output");

    expect_error(
        pred.compute(target, candidates, incompatible, workspace),
        ErrorCode::incompatible_configuration);

    Set target_snapshot(target);
    Set candidate_snapshot(candidates);

    expect_error(
        pred.compute(target, candidates, target, workspace),
        ErrorCode::invalid_argument);
    check(
        value(target.equals(target_snapshot)),
        "Aliasing validation changed target");

    expect_error(
        pred.compute(target, candidates, candidates, workspace),
        ErrorCode::invalid_argument);
    check(
        value(candidates.equals(candidate_snapshot)),
        "Aliasing validation changed candidates");

    auto wrong_count = value(Set::create(3));

    expect_error(
        Pred::create(std::cref(transitions), std::cref(wrong_count)),
        ErrorCode::dimension_mismatch);

    MockTransitions no_commands(4, 0);

    expect_error(
        Pred::create(std::cref(no_commands), std::cref(universe)),
        ErrorCode::invalid_argument);

    auto made_empty = value(pred.make_empty_set());

    check(
        pred.compatible_with(made_empty) && value(made_empty.is_empty()),
        "Incorrect compatible empty set");

    // Empty candidates must clear output without querying transitions.
    candidates.clear();
    output.fill();
    const auto calls = transitions.start_calls;

    success(pred.compute(target, candidates, output, workspace));
    expect_mask(output, 0);

    check(
        transitions.start_calls == calls,
        "Empty candidates traversed transitions");

    // A large command count must not overflow setup arithmetic.
    MockTransitions maximum_commands(
        4, std::numeric_limits<std::uint64_t>::max());

    maximum_commands.set(1, 1, {0});
    maximum_commands.set(1, 2, {1});

    auto maximum_pred = bind(maximum_commands, universe);
    auto maximum_workspace = value(maximum_pred.make_workspace());

    fill_mask(target, 2);
    expect_witness(maximum_pred, maximum_workspace, target, 1, 2);
}

void error_and_restart_checks() {
    auto universe = value(Set::create(3));
    auto target = empty(universe);
    fill_mask(target, 4); // {2}

    {
        MockTransitions mock(3, 2);
        mock.fail_workspace = true;

        auto pred = bind(mock, universe);
        auto error = expect_error(
            pred.make_workspace(),
            ErrorCode::backend_failure);

        check(
            error.operation == "MockTransitions::make_workspace",
            "Lost workspace error origin");
    }

    {
        MockTransitions mock(3, 2);
        mock.fail_start = MockTransitions::Key{1, 1};

        auto pred = bind(mock, universe);
        auto workspace = value(pred.make_workspace());

        auto error = expect_error(
            pred.find(StateId{1}, target, workspace),
            ErrorCode::backend_failure);

        check(
            error.operation == "MockTransitions::start"
                && error.message.find("state 1, command 1")
                    != std::string::npos,
            "Lost query error context");

        check(
            mock.start_calls == 1,
            "Start failure was treated as a losing command");
    }

    {
        MockTransitions mock(3, 2);
        mock.set(1, 1, {2});
        mock.set(1, 2, {2});
        mock.fail_next = MockTransitions::Key{1, 1};
        mock.fail_after = 1;

        auto pred = bind(mock, universe);
        auto workspace = value(pred.make_workspace());

        auto error = expect_error(
            pred.find(StateId{1}, target, workspace),
            ErrorCode::backend_failure);

        check(
            error.operation == "MockTransitions::next",
            "Lost traversal error origin");

        check(
            mock.start_calls == 1,
            "Traversal failure was swallowed");
    }

    {
        MockTransitions mock(3, 2);
        mock.set(1, 1, {3, 2});
        mock.set(1, 2, {2});
        mock.fail_next = MockTransitions::Key{1, 1};
        mock.fail_after = 1;

        auto pred = bind(mock, universe);
        auto workspace = value(pred.make_workspace());

        // First successor rejects command 1. Its remaining traversal
        // must be skipped, and command 2 must start a fresh query.
        expect_witness(pred, workspace, target, 1, 2);

        check(
            mock.start_calls == 2 && mock.next_calls == 3,
            "Counterexample did not stop traversal");

        expect_witness(pred, workspace, target, 1, 2);
    }

    {
        MockTransitions mock(3, 1);
        mock.set(1, 1, {4}); // Deliberately invalid provider output.

        auto pred = bind(mock, universe);
        auto workspace = value(pred.make_workspace());

        expect_error(
            pred.find(StateId{1}, target, workspace),
            ErrorCode::internal_invariant_violation);
    }

    {
        MockTransitions mock(3, 1);
        mock.set(1, 1, {2});
        mock.set(3, 1, {2});
        mock.fail_next = MockTransitions::Key{3, 1};

        auto pred = bind(mock, universe);
        auto workspace = value(pred.make_workspace());
        auto candidates = empty(universe);
        auto output = empty(universe);

        fill_mask(candidates, 10); // {1,3}

        auto error = expect_error(
            pred.compute(target, candidates, output, workspace),
            ErrorCode::backend_failure);

        check(
            error.operation == "MockTransitions::next"
                && error.message.find("candidate 3") != std::string::npos,
            "Lost compute error context");

        check(
            output.compatible_with(universe),
            "Failure invalidated output context");

        expect_mask(candidates, 10);
        expect_mask(target, 4);

        // Failed output is not a completed predecessor result.
        output.clear();
        fill_mask(candidates, 2);

        success(pred.compute(target, candidates, output, workspace));
        expect_mask(output, 2);
    }
}

void boundary_checks() {
    for (auto count :
         std::array<std::uint64_t, 7>{0, 1, 63, 64, 65, 127, 128}) {
        auto universe = value(Set::create(count));
        MockTransitions mock(count, 1);

        for (std::uint64_t state = 1; state <= count; ++state) {
            mock.set(state, 1, {state});
        }

        auto pred = bind(mock, universe);
        auto workspace = value(pred.make_workspace());
        auto target = empty(universe);
        auto candidates = empty(universe);
        auto output = empty(universe);

        success(target.set(StateId{count}));
        candidates.fill();

        success(pred.compute(target, candidates, output, workspace));

        for (std::uint64_t state = 0; state <= count; ++state) {
            check(
                value(output.contains(StateId{state})) == (state == count),
                "Boundary result incorrect");
        }

        const auto used = count % 64 + 1;

        if (used < 64) {
            check(
                (output.words().back() >> used) == 0,
                "Nonzero output tail");
        }

        candidates.clear();
        success(candidates.set(StateId{count}));
        const auto starts = mock.start_calls;

        success(pred.compute(target, candidates, output, workspace));

        check(
            mock.start_calls == starts + 1,
            "Noncandidate states were queried");
    }
}

void exhaustive_checks() {
    constexpr std::uint64_t count = 2;

    auto universe = value(Set::create(count));
    auto target = empty(universe);
    auto candidates = empty(universe);
    auto output = empty(universe);

    std::uint64_t finds = 0;
    std::uint64_t computations = 0;

    // Four ordinary state-command pairs, each with eight possible
    // successor sets: 8^4 = 4096 transition systems.
    for (std::uint64_t graph = 0; graph < 4096; ++graph) {
        MockTransitions mock(count, 2);

        std::array<std::array<std::uint64_t, 2>, 3> successors{
            {{{1, 1}}, {{0, 0}}, {{0, 0}}}
        };

        for (std::uint64_t state = 1; state <= count; ++state) {
            for (std::uint64_t command = 1; command <= 2; ++command) {
                const auto shift =
                    3 * ((state - 1) * 2 + command - 1);

                const auto mask = (graph >> shift) & 7;

                successors[static_cast<std::size_t>(state)]
                          [static_cast<std::size_t>(command - 1)] = mask;

                mock.set_mask(state, command, mask);
            }
        }

        auto pred = bind(mock, universe);
        auto workspace = value(pred.make_workspace());

        for (std::uint64_t target_mask = 0; target_mask < 8; ++target_mask) {
            fill_mask(target, target_mask);
            std::uint64_t winning = 0;

            for (std::uint64_t state = 0; state <= count; ++state) {
                std::uint64_t expected = 0;

                // Independent brute-force witness calculation.
                for (std::uint64_t command = 1; command <= 2; ++command) {
                    const auto next =
                        successors[static_cast<std::size_t>(state)]
                                  [static_cast<std::size_t>(command - 1)];

                    bool all = next != 0;

                    for (std::uint64_t successor = 0;
                         successor <= count;
                         ++successor) {
                        if ((next & (std::uint64_t{1} << successor)) != 0
                            && (target_mask
                                & (std::uint64_t{1} << successor)) == 0) {
                            all = false;
                        }
                    }

                    if (all) {
                        expected = command;
                        break;
                    }
                }

                expect_witness(
                    pred, workspace, target, state, expected);

                if (expected != 0) {
                    winning |= std::uint64_t{1} << state;
                }

                ++finds;
            }

            for (std::uint64_t candidate_mask = 0;
                 candidate_mask < 8;
                 ++candidate_mask) {
                fill_mask(candidates, candidate_mask);
                output.fill();

                success(pred.compute(
                    target, candidates, output, workspace));

                expect_mask(output, candidate_mask & winning);
                expect_mask(target, target_mask);
                expect_mask(candidates, candidate_mask);

                ++computations;
            }
        }
    }

    std::cout
        << "PASS: " << finds << " witness and "
        << computations << " predecessor oracle comparisons\n";
}

int main() {
    try {
        focused_checks();
        std::cout
            << "PASS: witnesses, candidate restriction, compatibility and aliasing\n";

        error_and_restart_checks();
        std::cout
            << "PASS: error propagation, short-circuit rejection and cursor restart\n";

        boundary_checks();
        std::cout << "PASS: word boundaries and tail bits\n";

        exhaustive_checks();

        std::cout << "All ExplicitPredecessor checks passed\n";
        return 0;
    }
    catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}