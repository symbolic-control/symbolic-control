#include <symbolic/controllers/dense_policy.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

using namespace symbolic;
using Set = PackedStateSet;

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

template<class Decision>
void expect_decision(const DensePolicy& policy, std::uint64_t state) {
    const auto decision = value(policy.query(StateId{state}));

    check(
        std::holds_alternative<Decision>(decision),
        "Incorrect policy decision");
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

void policy_checks() {
    auto domain = value(Set::create(4));

    for (auto id : std::array<std::uint64_t, 3>{1, 2, 4}) {
        success(domain.set(StateId{id}));
    }

    auto terminals = value(domain.make_empty());
    success(terminals.set(StateId{4}));

    std::vector<CommandId> commands{{0}, {2}, {1}, {0}, {0}};

    auto policy = value(
        DensePolicy::create(domain, terminals, 2, commands));

    check(policy.ordinary_state_count() == 4, "Incorrect state count");
    check(policy.command_count() == 2, "Incorrect command count");

    check(
        value(policy.winning_domain().equals(domain)),
        "Incorrect winning domain");

    // Valid query decisions.
    expect_decision<OutsideWinningDomain>(policy, 0);
    expect_command(policy, 1, 2);
    expect_command(policy, 2, 1);
    expect_decision<OutsideWinningDomain>(policy, 3);
    expect_decision<TargetReached>(policy, 4);

    // Invalid query identifiers.
    expect_error(
        policy.query(StateId{5}),
        ErrorCode::invalid_identifier);

    expect_error(
        policy.query(StateId{
            std::numeric_limits<std::uint64_t>::max()}),
        ErrorCode::invalid_identifier);

    // Command count must be positive.
    expect_error(
        DensePolicy::create(domain, terminals, 0, commands),
        ErrorCode::invalid_argument);

    // The table must contain exactly N + 1 entries.
    for (auto size : std::array<std::size_t, 3>{0, 4, 6}) {
        std::vector<CommandId> wrong_size(size, CommandId{0});

        expect_error(
            DensePolicy::create(domain, terminals, 2, wrong_size),
            ErrorCode::dimension_mismatch);
    }

    // Separate create() calls produce incompatible universes.
    for (auto count : std::array<std::uint64_t, 2>{4, 5}) {
        auto incompatible = value(Set::create(count));

        expect_error(
            DensePolicy::create(domain, incompatible, 2, commands),
            ErrorCode::incompatible_configuration);
    }

    // The winning domain must exclude state zero.
    {
        Set bad_domain(domain);
        success(bad_domain.set(outside_state));

        expect_error(
            DensePolicy::create(
                std::move(bad_domain), terminals, 2, commands),
            ErrorCode::invalid_argument);
    }

    // Terminal states must belong to the winning domain.
    for (auto id : std::array<std::uint64_t, 2>{0, 3}) {
        Set bad_terminals(terminals);
        success(bad_terminals.set(StateId{id}));

        expect_error(
            DensePolicy::create(domain, bad_terminals, 2, commands),
            ErrorCode::invalid_argument);
    }

    // Commands above command_count are invalid at every position.
    for (std::size_t i = 0; i < commands.size(); ++i) {
        auto bad_commands = commands;
        bad_commands[i] = CommandId{3};

        expect_error(
            DensePolicy::create(domain, terminals, 2, bad_commands),
            ErrorCode::invalid_identifier);
    }

    // Outside and terminal states require command zero.
    for (auto i : std::array<std::size_t, 3>{0, 3, 4}) {
        auto bad_commands = commands;
        bad_commands[i] = CommandId{1};

        expect_error(
            DensePolicy::create(domain, terminals, 2, bad_commands),
            ErrorCode::invalid_argument);
    }

    // Winning nonterminal states require a nonzero command.
    for (auto i : std::array<std::size_t, 2>{1, 2}) {
        auto bad_commands = commands;
        bad_commands[i] = CommandId{0};

        expect_error(
            DensePolicy::create(domain, terminals, 2, bad_commands),
            ErrorCode::invalid_argument);
    }

    // Changing the inputs must not change the constructed policy.
    commands[1] = CommandId{1};
    domain.clear();
    terminals.clear();

    expect_command(policy, 1, 2);
    expect_command(policy, 2, 1);
    expect_decision<TargetReached>(policy, 4);

    // Copy and move construction preserve decisions.
    DensePolicy copy(policy);
    DensePolicy moved(std::move(copy));

    expect_command(moved, 1, 2);
    expect_decision<TargetReached>(moved, 4);

    // Only destroy the moved-from copy.
}

void boundary_checks() {
    for (auto n :
         std::array<std::uint64_t, 7>{0, 1, 63, 64, 65, 127, 128}) {
        auto domain = value(Set::create(n));
        auto terminals = value(domain.make_empty());

        std::vector<CommandId> commands(
            static_cast<std::size_t>(n) + 1,
            CommandId{0});

        // An empty winning domain is valid.
        auto empty_policy = value(
            DensePolicy::create(domain, terminals, 1, commands));

        expect_decision<OutsideWinningDomain>(empty_policy, 0);
        expect_decision<OutsideWinningDomain>(empty_policy, n);

        if (n > 0) {
            // The largest valid state can carry a command.
            success(domain.set(StateId{n}));
            commands[static_cast<std::size_t>(n)] = CommandId{1};

            auto controlled = value(
                DensePolicy::create(domain, terminals, 1, commands));

            expect_command(controlled, n, 1);
            expect_decision<OutsideWinningDomain>(controlled, 0);

            // The largest valid state can also be terminal.
            success(terminals.set(StateId{n}));
            commands[static_cast<std::size_t>(n)] = CommandId{0};

            auto terminal = value(
                DensePolicy::create(domain, terminals, 1, commands));

            expect_decision<TargetReached>(terminal, n);
        }
    }

    // The maximum uint64_t command identifier is valid
    // when command_count has that same value.
    auto domain = value(Set::create(1));
    success(domain.set(StateId{1}));

    auto terminals = value(domain.make_empty());
    constexpr auto maximum =
        std::numeric_limits<std::uint64_t>::max();

    const std::array<CommandId, 2> commands{{{0}, {maximum}}};

    auto policy = value(DensePolicy::create(
        std::move(domain), terminals, maximum, commands));

    expect_command(policy, 1, maximum);
}

int main() {
    try {
        policy_checks();
        boundary_checks();

        std::cout << "All DensePolicy checks passed\n";
        return 0;
    }
    catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}