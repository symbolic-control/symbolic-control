#include <symbolic/controllers/dense_policy_builder.hpp>

#include <array>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <variant>

using namespace symbolic;
using Set = PackedStateSet;
using Builder = DensePolicyBuilder;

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
    check(!result.has_value(), "Expected an error");
    check(result.error().code == expected, "Incorrect error code");
}

void expect_domain(const Builder& builder, const Set& expected) {
    check(
        value(builder.recorded_domain().equals(expected)),
        "Builder membership changed unexpectedly");
}

void expect_command(
    const DensePolicy& policy,
    std::uint64_t state,
    std::uint64_t command)
{
    const auto decision = value(policy.query(StateId{state}));

    check(
        std::holds_alternative<ApplyCommand>(decision),
        "Expected ApplyCommand");

    check(
        std::get<ApplyCommand>(decision).command.value == command,
        "Incorrect command identifier");
}

template<class Decision>
void expect_decision(const DensePolicy& policy, std::uint64_t state) {
    const auto decision = value(policy.query(StateId{state}));

    check(
        std::holds_alternative<Decision>(decision),
        "Incorrect policy decision");
}

void recording_checks() {
    auto reference = value(Set::create(128));
    reference.fill(); // Only its universe identity matters to create().

    expect_error(
        Builder::create(reference, 0),
        ErrorCode::invalid_argument);

    auto builder = value(Builder::create(reference, 2));

    check(builder.ordinary_state_count() == 128, "Incorrect state count");
    check(builder.command_count() == 2, "Incorrect command count");
    check(builder.compatible_with(reference), "Incorrect universe");

    check(
        value(builder.recorded_domain().is_empty()),
        "Builder must start empty");

    auto expected = value(reference.make_empty());
    auto terminals = value(reference.make_empty());

    success(terminals.set(StateId{64}));
    success(terminals.set(StateId{65}));

    success(builder.record_command(StateId{1}, CommandId{2}));
    success(builder.record_command(StateId{128}, CommandId{1}));
    success(builder.mark_terminal(terminals));

    for (auto id : std::array<std::uint64_t, 4>{1, 64, 65, 128}) {
        success(expected.set(StateId{id}));
    }

    expect_domain(builder, expected);

    // State zero cannot receive a decision.
    expect_error(
        builder.record_command(StateId{0}, CommandId{1}),
        ErrorCode::invalid_argument);

    // Invalid state identifiers.
    for (auto id : std::array<std::uint64_t, 2>{
             129, std::numeric_limits<std::uint64_t>::max()}) {
        expect_error(
            builder.record_command(StateId{id}, CommandId{1}),
            ErrorCode::invalid_identifier);
    }

    // Invalid command identifiers.
    for (auto id : std::array<std::uint64_t, 3>{
             0, 3, std::numeric_limits<std::uint64_t>::max()}) {
        expect_error(
            builder.record_command(StateId{2}, CommandId{id}),
            ErrorCode::invalid_identifier);
    }

    // Identical and different duplicate decisions are rejected.
    expect_error(
        builder.record_command(StateId{1}, CommandId{2}),
        ErrorCode::invalid_argument);

    expect_error(
        builder.record_command(StateId{1}, CommandId{1}),
        ErrorCode::invalid_argument);

    // A terminal state cannot be overwritten with a command.
    expect_error(
        builder.record_command(StateId{64}, CommandId{1}),
        ErrorCode::invalid_argument);

    // Terminal decisions cannot be recorded twice.
    expect_error(
        builder.mark_terminal(terminals),
        ErrorCode::invalid_argument);

    expect_domain(builder, expected);

    // Independently created universes are incompatible.
    for (auto n : std::array<std::uint64_t, 2>{128, 127}) {
        auto incompatible = value(Set::create(n));

        expect_error(
            builder.mark_terminal(incompatible),
            ErrorCode::incompatible_configuration);
    }

    // A terminal request containing state zero must fail completely.
    {
        auto invalid = value(reference.make_empty());
        success(invalid.set(outside_state));
        success(invalid.set(StateId{2}));

        expect_error(
            builder.mark_terminal(invalid),
            ErrorCode::invalid_argument);
    }

    // A late overlap must not partially record earlier states.
    {
        auto overlap = value(reference.make_empty());
        success(overlap.set(StateId{2}));
        success(overlap.set(StateId{127}));
        success(overlap.set(StateId{128}));

        expect_error(
            builder.mark_terminal(overlap),
            ErrorCode::invalid_argument);
    }

    // An empty compatible terminal request is a successful no-op.
    auto empty = value(reference.make_empty());
    success(builder.mark_terminal(empty));

    expect_domain(builder, expected);

    // State 2 must still be unrecorded after the failed requests.
    success(builder.record_command(StateId{2}, CommandId{1}));
    success(expected.set(StateId{2}));

    const auto* original_storage =
        builder.recorded_domain().words().data();

    // Finalize after recording the decisions.
    auto result = std::move(builder).finish(expected);
    auto policy = value(std::move(result));

    // Do not use builder again after finish().

    check(
        policy.winning_domain().words().data() == original_storage,
        "finish() copied membership storage");

    check(
        value(policy.winning_domain().equals(expected)),
        "Incorrect policy domain");

    expect_command(policy, 1, 2);
    expect_command(policy, 2, 1);
    expect_command(policy, 128, 1);

    expect_decision<TargetReached>(policy, 64);
    expect_decision<TargetReached>(policy, 65);

    expect_decision<OutsideWinningDomain>(policy, 0);
    expect_decision<OutsideWinningDomain>(policy, 127);

    expect_error(
        policy.query(StateId{129}),
        ErrorCode::invalid_identifier);

    // Changing input sets must not change the completed policy.
    expected.clear();
    terminals.clear();

    expect_command(policy, 1, 2);
    expect_decision<TargetReached>(policy, 64);
}

void finalization_checks() {
    // Each finish() attempt requires a fresh builder.
    for (int test = 0; test < 5; ++test) {
        auto reference = value(Set::create(3));
        auto builder = value(Builder::create(reference, 1));

        success(builder.record_command(StateId{1}, CommandId{1}));

        auto expected = value(reference.make_empty());

        if (test == 0) {
            // Recorded state 1 is missing from expected_domain.
            expect_error(
                std::move(builder).finish(expected),
                ErrorCode::invalid_argument);
        }
        else if (test == 1) {
            // Expected state 2 has no recorded decision.
            success(expected.set(StateId{1}));
            success(expected.set(StateId{2}));

            expect_error(
                std::move(builder).finish(expected),
                ErrorCode::invalid_argument);
        }
        else if (test == 2) {
            success(expected.set(StateId{1}));
            success(expected.set(outside_state));

            expect_error(
                std::move(builder).finish(expected),
                ErrorCode::invalid_argument);
        }
        else {
            auto incompatible = value(
                Set::create(test == 3 ? 3u : 2u));

            expect_error(
                std::move(builder).finish(incompatible),
                ErrorCode::incompatible_configuration);
        }

        // Only destroy builder after a failed finish().
    }
}

void boundary_checks() {
    for (auto n :
         std::array<std::uint64_t, 7>{0, 1, 63, 64, 65, 127, 128}) {
        auto reference = value(Set::create(n));
        auto expected = value(reference.make_empty());

        auto empty_builder = value(Builder::create(reference, 1));
        success(empty_builder.mark_terminal(expected));

        auto empty_policy = value(
            std::move(empty_builder).finish(expected));

        expect_decision<OutsideWinningDomain>(empty_policy, 0);
        expect_decision<OutsideWinningDomain>(empty_policy, n);

        if (n > 0) {
            success(expected.set(StateId{n}));

            auto controlled = value(Builder::create(reference, 1));
            success(controlled.record_command(
                StateId{n}, CommandId{1}));

            auto policy = value(
                std::move(controlled).finish(expected));

            expect_command(policy, n, 1);

            auto terminal = value(Builder::create(reference, 1));
            success(terminal.mark_terminal(expected));

            auto terminal_policy = value(
                std::move(terminal).finish(expected));

            expect_decision<TargetReached>(terminal_policy, n);
        }
    }
}

int main() {
    try {
        recording_checks();
        finalization_checks();
        boundary_checks();

        std::cout << "All DensePolicyBuilder checks passed\n";
        return 0;
    }
    catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}