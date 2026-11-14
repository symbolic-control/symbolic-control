#include <symbolic/controllers/dense_policy.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <symbolic/controllers/policy.hpp>
#include <symbolic/core/error.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>

namespace symbolic {

DensePolicy::DensePolicy(
    Set winning_domain,
    std::uint64_t command_count,
    std::vector<CommandId> commands) noexcept
    : winning_domain_(std::move(winning_domain)),
      command_count_(command_count),
      commands_(std::move(commands))
{
}

Result<DensePolicy> DensePolicy::create(
    Set winning_domain,
    const Set& terminal_states,
    std::uint64_t command_count,
    std::span<const CommandId> commands)
{
    const auto failure = [](ErrorCode code, std::string message) {
        return Result<DensePolicy>::failure(Error{
            code,
            "DensePolicy::create",
            std::move(message)
        });
    };

    if (command_count == 0) {
        return failure(
            ErrorCode::invalid_argument,
            "The command count must be positive.");
    }

    if (!winning_domain.compatible_with(terminal_states)) {
        return failure(
            ErrorCode::incompatible_configuration,
            "The winning domain and terminal states must share a universe.");
    }

    const auto state_count = winning_domain.ordinary_state_count();

    // Check before conversion and before adding storage for state zero.
    if (state_count >= std::numeric_limits<std::size_t>::max()) {
        return failure(
            ErrorCode::arithmetic_overflow,
            "The command-table size is not representable.");
    }

    const auto table_size =
        static_cast<std::size_t>(state_count) + 1;

    if (commands.size() != table_size) {
        return failure(
            ErrorCode::dimension_mismatch,
            "The command table must contain one entry for each state, including zero.");
    }

    const std::vector<CommandId> capacity_probe;

    if (table_size > capacity_probe.max_size()) {
        return failure(
            ErrorCode::resource_exhausted,
            "The command table exceeds vector capacity.");
    }

    auto contains_outside = winning_domain.contains(outside_state);

    if (!contains_outside) {
        return Result<DensePolicy>::failure(
            std::move(contains_outside).error());
    }

    if (contains_outside.value()) {
        return failure(
            ErrorCode::invalid_argument,
            "The winning domain must exclude outside_state.");
    }

    for (std::size_t i = 0; i < table_size; ++i) {
        const StateId state{static_cast<std::uint64_t>(i)};
        const CommandId command = commands[i];

        if (command.value > command_count) {
            return failure(
                ErrorCode::invalid_identifier,
                "The command at state " + std::to_string(state.value)
                    + " exceeds command_count.");
        }

        auto winning = winning_domain.contains(state);

        if (!winning) {
            return Result<DensePolicy>::failure(
                std::move(winning).error());
        }

        auto terminal = terminal_states.contains(state);

        if (!terminal) {
            return Result<DensePolicy>::failure(
                std::move(terminal).error());
        }

        if (terminal.value() && !winning.value()) {
            return failure(
                ErrorCode::invalid_argument,
                "Terminal state " + std::to_string(state.value)
                    + " is outside the winning domain.");
        }

        if (terminal.value() || !winning.value()) {
            if (command.value != 0) {
                return failure(
                    ErrorCode::invalid_argument,
                    "State " + std::to_string(state.value)
                        + " must have command zero because it is terminal or outside the domain.");
            }
        }
        else if (command.value == 0) {
            return failure(
                ErrorCode::invalid_argument,
                "Winning nonterminal state "
                    + std::to_string(state.value)
                    + " must have a nonzero command.");
        }
    }

    try {
        std::vector<CommandId> owned_commands(
            commands.begin(),
            commands.end());

        return Result<DensePolicy>::success(DensePolicy(
            std::move(winning_domain),
            command_count,
            std::move(owned_commands)));
    }
    catch (const std::bad_alloc&) {
        return failure(
            ErrorCode::resource_exhausted,
            "Unable to allocate command-table storage.");
    }
    catch (const std::length_error&) {
        return failure(
            ErrorCode::resource_exhausted,
            "The command table exceeds container limits.");
    }
}

Result<PolicyDecision> DensePolicy::query(StateId state) const
{
    if (state.value > ordinary_state_count()) {
        return Result<PolicyDecision>::failure(Error{
            ErrorCode::invalid_identifier,
            "DensePolicy::query",
            "State identifier exceeds ordinary_state_count()."
        });
    }

    auto winning = winning_domain_.contains(state);

    if (!winning) {
        return Result<PolicyDecision>::failure(
            std::move(winning).error());
    }

    if (!winning.value()) {
        return Result<PolicyDecision>::success(
            PolicyDecision{OutsideWinningDomain{}});
    }

    const auto index = static_cast<std::size_t>(state.value);
    const CommandId command = commands_[index];

    if (command.value == 0) {
        return Result<PolicyDecision>::success(
            PolicyDecision{TargetReached{}});
    }

    return Result<PolicyDecision>::success(
        PolicyDecision{ApplyCommand{command}});
}

} // namespace symbolic
