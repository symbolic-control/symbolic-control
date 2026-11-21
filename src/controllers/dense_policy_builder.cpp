#include <symbolic/controllers/dense_policy_builder.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>
#include <utility>

#include <symbolic/controllers/dense_policy.hpp>
#include <symbolic/core/error.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>

namespace symbolic {

DensePolicyBuilder::DensePolicyBuilder(
    Set recorded_domain,
    std::uint64_t command_count,
    detail::DenseCommandTable commands) noexcept
    : recorded_domain_(std::move(recorded_domain)),
      command_count_(command_count),
      commands_(std::move(commands))
{
}

Result<DensePolicyBuilder> DensePolicyBuilder::create(
    const Set& universe_reference,
    std::uint64_t command_count)
{
    const auto failure = [](ErrorCode code, std::string message) {
        return Result<DensePolicyBuilder>::failure(Error{
            code,
            "DensePolicyBuilder::create",
            std::move(message)
        });
    };

    if (command_count == 0) {
        return failure(
            ErrorCode::invalid_argument,
            "The command count must be positive.");
    }

    const auto state_count = universe_reference.ordinary_state_count();

    // Check before conversion and before adding storage for state zero.
    if (state_count >= std::numeric_limits<std::size_t>::max()) {
        return failure(
            ErrorCode::arithmetic_overflow,
            "The command-table size is not representable.");
    }

    const auto table_size =
        static_cast<std::size_t>(state_count) + 1;

    if (table_size > detail::DenseCommandTable::max_entries(command_count)) {
        return failure(
            ErrorCode::resource_exhausted,
            "The command table exceeds vector capacity.");
    }

    try {
        auto domain_result = universe_reference.make_empty();

        if (!domain_result) {
            return Result<DensePolicyBuilder>::failure(
                std::move(domain_result).error());
        }

        auto commands = detail::DenseCommandTable::zeroed(table_size, command_count);

        return Result<DensePolicyBuilder>::success(
            DensePolicyBuilder(
                std::move(domain_result).value(),
                command_count,
                std::move(commands)));
    }
    catch (const std::bad_alloc&) {
        return failure(
            ErrorCode::resource_exhausted,
            "Unable to allocate policy-builder storage.");
    }
    catch (const std::length_error&) {
        return failure(
            ErrorCode::resource_exhausted,
            "The policy-builder storage exceeds container limits.");
    }
}

Result<void> DensePolicyBuilder::record_command(
    StateId state,
    CommandId command)
{
    const auto failure = [](ErrorCode code, std::string message) {
        return Result<void>::failure(Error{
            code,
            "DensePolicyBuilder::record_command",
            std::move(message)
        });
    };

    if (state.value > ordinary_state_count()) {
        return failure(
            ErrorCode::invalid_identifier,
            "State identifier exceeds ordinary_state_count().");
    }

    if (state.value == outside_state.value) {
        return failure(
            ErrorCode::invalid_argument,
            "outside_state must not receive a decision.");
    }

    if (command.value == 0 || command.value > command_count_) {
        return failure(
            ErrorCode::invalid_identifier,
            "Command identifier must be between one and command_count().");
    }

    auto recorded = recorded_domain_.contains(state);

    if (!recorded) {
        return Result<void>::failure(
            std::move(recorded).error());
    }

    if (recorded.value()) {
        return failure(
            ErrorCode::invalid_argument,
            "State " + std::to_string(state.value)
                + " already has a decision.");
    }

    auto added = recorded_domain_.set(state);

    if (!added) {
        return Result<void>::failure(
            std::move(added).error());
    }

    // This trivial assignment cannot fail after recording membership.
    commands_.set(static_cast<std::size_t>(state.value), command);

    return Result<void>::success();
}

Result<void> DensePolicyBuilder::mark_terminal(const Set& states)
{
    const auto failure = [](ErrorCode code, std::string message) {
        return Result<void>::failure(Error{
            code,
            "DensePolicyBuilder::mark_terminal",
            std::move(message)
        });
    };

    if (!compatible_with(states)) {
        return failure(
            ErrorCode::incompatible_configuration,
            "The terminal states must share the builder's universe.");
    }

    auto contains_outside = states.contains(outside_state);

    if (!contains_outside) {
        return Result<void>::failure(
            std::move(contains_outside).error());
    }

    if (contains_outside.value()) {
        return failure(
            ErrorCode::invalid_argument,
            "Terminal states must exclude outside_state.");
    }

    const auto recorded_words = recorded_domain_.words();
    const auto terminal_words = states.words();

    // Validate the complete request before changing membership.
    for (std::size_t i = 0; i < recorded_words.size(); ++i) {
        if ((recorded_words[i] & terminal_words[i]) != 0) {
            return failure(
                ErrorCode::invalid_argument,
                "Terminal states overlap previously recorded decisions.");
        }
    }

    // Unrecorded states already have zero command entries.
    return recorded_domain_.assign_union(recorded_domain_, states);
}

void DensePolicyBuilder::clear_decisions() noexcept
{
    recorded_domain_.clear();
    commands_.clear();
}

Result<DensePolicyBuilder::Policy> DensePolicyBuilder::finish(
    const Set& expected_domain) &&
{
    const auto failure = [](ErrorCode code, std::string message) {
        return Result<Policy>::failure(Error{
            code,
            "DensePolicyBuilder::finish",
            std::move(message)
        });
    };

    // After this call, only destruction is allowed, even on failure.
    if (!compatible_with(expected_domain)) {
        return failure(
            ErrorCode::incompatible_configuration,
            "The expected domain must share the builder's universe.");
    }

    auto contains_outside = expected_domain.contains(outside_state);

    if (!contains_outside) {
        return Result<Policy>::failure(
            std::move(contains_outside).error());
    }

    if (contains_outside.value()) {
        return failure(
            ErrorCode::invalid_argument,
            "The expected domain must exclude outside_state.");
    }

    auto equal = recorded_domain_.equals(expected_domain);

    if (!equal) {
        return Result<Policy>::failure(
            std::move(equal).error());
    }

    if (!equal.value()) {
        return failure(
            ErrorCode::invalid_argument,
            "The recorded domain must exactly match the expected domain.");
    }

    // Validate everything before moving storage. This also supports
    // expected_domain referring to recorded_domain_ itself.
    return Result<Policy>::success(Policy(
        std::move(recorded_domain_),
        command_count_,
        std::move(commands_)));
}

} // namespace symbolic