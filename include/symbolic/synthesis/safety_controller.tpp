#pragma once

#include <concepts>
#include <cstdint>
#include <string>
#include <utility>

#include<symbolic/synthesis/safety_controller.hpp>
#include <symbolic/core/error.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/synthesis/safety.hpp>

namespace symbolic {

template<class Provider, class Builder>
    requires PredecessorProvider<Provider>
          && CommandWitnessProvider<Provider>
          && PolicyBuilder<Builder>
          && std::move_constructible<Builder>
          && std::same_as<
                 typename Provider::Set,
                 typename Builder::Set>
[[nodiscard]]
Result<typename Builder::Policy> synthesize_safety_controller(
    const Provider& provider,
    const typename Provider::Set& safe,
    Builder builder)
{
    using Policy = typename Builder::Policy;

    const auto failure = [](ErrorCode code, std::string message) {
        return Result<Policy>::failure(Error{
            code,
            "synthesize_safety_controller",
            std::move(message)
        });
    };

    const auto propagate = [](Error error, std::string context) {
        error.message +=
            " [synthesize_safety_controller: " + context + "]";

        return Result<Policy>::failure(std::move(error));
    };

    if (!provider.compatible_with(safe)
        || !builder.compatible_with(safe)) {
        return failure(
            ErrorCode::incompatible_configuration,
            "The safety set must be compatible with the provider and builder.");
    }

    const auto state_count = provider.ordinary_state_count();

    if (safe.ordinary_state_count() != state_count
        || builder.ordinary_state_count() != state_count) {
        return failure(
            ErrorCode::incompatible_configuration,
            "The safety set, provider, and builder must have matching state counts.");
    }

    const auto command_count = provider.command_count();
    const auto builder_command_count = builder.command_count();

    if (command_count == 0 || builder_command_count == 0) {
        return failure(
            ErrorCode::invalid_argument,
            "The provider and builder must have positive command counts.");
    }

    if (command_count != builder_command_count) {
        return failure(
            ErrorCode::incompatible_configuration,
            "The provider and builder must have matching command counts.");
    }

    auto contains_outside = safe.contains(outside_state);

    if (!contains_outside) {
        return propagate(
            std::move(contains_outside).error(),
            "validating the safety set");
    }

    if (contains_outside.value()) {
        return failure(
            ErrorCode::invalid_argument,
            "The safety set must exclude outside_state.");
    }

    auto builder_empty = builder.recorded_domain().is_empty();

    if (!builder_empty) {
        return propagate(
            std::move(builder_empty).error(),
            "checking the builder's recorded domain");
    }

    if (!builder_empty.value()) {
        return failure(
            ErrorCode::invalid_argument,
            "The policy builder must have no recorded decisions.");
    }

    auto domain_result = compute_safety_domain(provider, safe);

    if (!domain_result) {
        return propagate(
            std::move(domain_result).error(),
            "computing the safety winning domain");
    }

    auto domain = std::move(domain_result).value();
    auto domain_empty = domain.is_empty();

    if (!domain_empty) {
        return propagate(
            std::move(domain_empty).error(),
            "checking the safety winning domain");
    }

    if (!domain_empty.value()) {
        auto workspace_result = provider.make_workspace();

        if (!workspace_result) {
            return propagate(
                std::move(workspace_result).error(),
                "creating the command-witness workspace");
        }

        auto workspace = std::move(workspace_result).value();

        // Increment only while below the final identifier.
        // This avoids calculating state_count + 1.
        std::uint64_t id = 0;

        while (id < state_count) {
            ++id;

            const StateId state{id};
            auto winning = domain.contains(state);

            if (!winning) {
                return propagate(
                    std::move(winning).error(),
                    "checking winning membership at state "
                        + std::to_string(id));
            }

            if (!winning.value()) {
                continue;
            }

            auto witness = provider.find(state, domain, workspace);

            if (!witness) {
                return propagate(
                    std::move(witness).error(),
                    "finding a safety command at state "
                        + std::to_string(id));
            }

            if (!witness.value().has_value()) {
                return failure(
                    ErrorCode::internal_invariant_violation,
                    "Winning state " + std::to_string(id)
                        + " has no command preserving the completed winning domain.");
            }

            const CommandId command = *witness.value();

            if (command.value == 0 || command.value > command_count) {
                return failure(
                    ErrorCode::internal_invariant_violation,
                    "The witness provider returned an invalid command at state "
                        + std::to_string(id) + ".");
            }

            auto recorded = builder.record_command(state, command);

            if (!recorded) {
                return propagate(
                    std::move(recorded).error(),
                    "recording command "
                        + std::to_string(command.value)
                        + " at state "
                        + std::to_string(id));
            }
        }
    }

    // The resulting policy must own its decisions independently
    // of this temporary winning-domain object.
    return std::move(builder).finish(domain);
}

} // namespace symbolic