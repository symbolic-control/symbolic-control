#pragma once

#include <concepts>
#include <cstdint>
#include <new>
#include <string>
#include <utility>
#include <vector>

#include <symbolic/synthesis/safety_controller.hpp>
#include <symbolic/core/error.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/detail/visit_ordinary_members.hpp>
#include <symbolic/synthesis/safety.hpp>

namespace symbolic {

namespace detail {

template<class Provider, class Builder>
[[nodiscard]]
Result<void> validate_safety_synthesis(
    const Provider& provider,
    const typename Provider::Set& safe,
    const Builder& builder)
{
    const auto failure = [](ErrorCode code, std::string message) {
        return Result<void>::failure(Error{
            code,
            "synthesize_safety_controller",
            std::move(message)
        });
    };

    const auto propagate = [](Error error, std::string context) {
        error.message +=
            " [synthesize_safety_controller: " + context + "]";

        return Result<void>::failure(std::move(error));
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

    return Result<void>::success();
}

template<class Provider, class OnWitness>
inline constexpr bool supports_safety_pruning = requires(
    const Provider& provider,
    const typename Provider::Set& current,
    typename Provider::Set& next,
    typename Provider::Workspace& workspace,
    const OnWitness& on_witness)
{
    { provider.compute_decreasing_with_witnesses(current, next, workspace, on_witness) }
        -> std::same_as<Result<void>>;
};

template<class Provider, class Builder>
[[nodiscard]]
Result<typename Builder::Policy> synthesize_safety_controller_impl(
    const Provider& provider,
    const typename Provider::Set& safe,
    Builder& builder,
    SafetySynthesisOptions options)
{
    using Policy = typename Builder::Policy;
    using Set = typename Provider::Set;
    using Workspace = typename Provider::Workspace;

    const auto propagate = [](Error error, std::string context) {
        error.message +=
            " [synthesize_safety_controller: " + context + "]";

        return Result<Policy>::failure(std::move(error));
    };

    auto validated = detail::validate_safety_synthesis(provider, safe, builder);
    if (!validated) {
        return Result<Policy>::failure(std::move(validated).error());
    }
    const auto command_count = provider.command_count();

    const auto record_witness = [&builder, command_count](
        StateId state, CommandId command)
    {
        if (command.value == 0 || command.value > command_count) {
            return Result<void>::failure(Error{
                ErrorCode::internal_invariant_violation,
                "synthesize_safety_controller",
                "The witness provider returned an invalid command at state "
                    + std::to_string(state.value) + "."
            });
        }

        auto recorded = builder.record_command(state, command);
        if (!recorded) {
            recorded.error().message +=
                " [synthesize_safety_controller: recording command "
                + std::to_string(command.value) + " at state "
                + std::to_string(state.value) + "]";
        }
        return recorded;
    };

    const auto unsupported_pruning = [] {
        return Result<Policy>::failure({
            ErrorCode::unsupported_configuration, "synthesize_safety_controller",
            "Command pruning requires a predecessor that supports decreasing targets."
        });
    };
    const auto compute_pass = [&]<class OnWitness>(
        const Set& current, Set& next, Workspace& workspace, const OnWitness& on_witness)
    {
        if constexpr (supports_safety_pruning<Provider, OnWitness>) {
            if (options.prune_failed_commands) {
                return provider.compute_decreasing_with_witnesses(
                    current, next, workspace, on_witness);
            }
        }
        return provider.compute_with_witnesses(current, current, next, workspace, on_witness);
    };

    if (options.witness_storage == SafetyWitnessStorage::reuse_builder) {
        const auto write_witness = WitnessWithoutOutputAccess{record_witness};
        if constexpr (requires(const Set& current, Set& next, Workspace& workspace) {
            { builder.clear_decisions() } noexcept -> std::same_as<void>;
            {
                provider.compute_with_witnesses(current, current, next, workspace, write_witness)
            } -> std::same_as<Result<void>>;
        }) {
            if (options.prune_failed_commands &&
                !supports_safety_pruning<Provider, decltype(write_witness)>) {
                return unsupported_pruning();
            }
            bool first_pass = true;
            auto domain = compute_safety_fixed_point(
                provider, safe,
                [&](const Set& current, Set& next, Workspace& workspace) {
                    if (!std::exchange(first_pass, false)) {
                        builder.clear_decisions();
                    }
                    return compute_pass(current, next, workspace, write_witness);
                });
            if (!domain) {
                return propagate(std::move(domain).error(), "computing the safety winning domain");
            }
            return std::move(builder).finish(domain.value());
        } else {
            return Result<Policy>::failure({
                ErrorCode::unsupported_configuration,
                "synthesize_safety_controller",
                "Builder reuse requires clear_decisions() and a predecessor that emits witnesses."
            });
        }
    }
    if (options.witness_storage != SafetyWitnessStorage::buffered) {
        return Result<Policy>::failure({
            ErrorCode::invalid_argument,
            "synthesize_safety_controller",
            "Unknown safety witness storage."
        });
    }

    std::vector<std::pair<StateId, CommandId>> witnesses;
    const auto collect_witness = [&witnesses](StateId state, CommandId command) {
        try {
            witnesses.emplace_back(state, command);
        } catch (const std::bad_alloc&) {
            return Result<void>::failure(Error{
                ErrorCode::resource_exhausted,
                "synthesize_safety_controller",
                "Cannot store witnesses for the current safety pass."
            });
        }
        return Result<void>::success();
    };

    const auto on_witness = detail::WitnessWithoutOutputAccess{collect_witness};
    constexpr bool emits_witnesses = requires(
        const Set& current, Set& next, Workspace& workspace)
    {
        {
            provider.compute_with_witnesses(
                current, current, next, workspace, on_witness)
        } -> std::same_as<Result<void>>;
    };

    if (options.prune_failed_commands &&
        (!emits_witnesses || !supports_safety_pruning<Provider, decltype(on_witness)>)) {
        return unsupported_pruning();
    }

    auto domain_result = detail::compute_safety_fixed_point(
        provider, safe,
        [&](const Set& current, Set& next, Workspace& workspace) {
            if constexpr (emits_witnesses) {
                // Each pass overwrites provisional choices. The final pass
                // leaves only witnesses certified against the stable domain.
                witnesses.clear();
                return compute_pass(current, next, workspace, on_witness);
            } else {
                return provider.compute(current, current, next, workspace);
            }
        });

    if (!domain_result) {
        return propagate(
            std::move(domain_result).error(),
            "computing the safety winning domain");
    }

    auto domain = std::move(domain_result).value();
    if constexpr (emits_witnesses) {
        for (const auto& [state, command] : witnesses) {
            auto recorded = record_witness(state, command);
            if (!recorded) {
                return Result<Policy>::failure(std::move(recorded).error());
            }
        }
        return std::move(builder).finish(domain);
    }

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

        const auto record_state = [&](StateId state) -> Result<void> {
            auto witness = provider.find(state, domain, workspace);
            if (!witness) {
                witness.error().message +=
                    " [finding a safety command at state "
                    + std::to_string(state.value) + "]";
                return Result<void>::failure(std::move(witness).error());
            }
            if (!witness.value().has_value()) {
                return Result<void>::failure(Error{
                    ErrorCode::internal_invariant_violation,
                    "synthesize_safety_controller",
                    "Winning state " + std::to_string(state.value)
                        + " has no command preserving the completed winning domain."
                });
            }

            return record_witness(state, *witness.value());
        };

        auto extracted = detail::visit_ordinary_members(domain, record_state);
        if (!extracted) {
            return propagate(
                std::move(extracted).error(),
                "extracting safety commands");
        }
    }

    // The resulting policy must own its decisions independently
    // of this temporary winning-domain object.
    return std::move(builder).finish(domain);
}

} // namespace detail

template<class Provider, class Builder>
    requires PredecessorProvider<Provider>
          && CommandWitnessProvider<Provider>
          && PolicyBuilder<Builder>
          && std::move_constructible<Builder>
          && std::same_as<
                 typename Provider::Set,
                 typename Builder::Set>
Result<typename Builder::Policy> synthesize_safety_controller(
    const Provider& provider,
    const typename Provider::Set& safe,
    Builder builder)
{
    return detail::synthesize_safety_controller_impl(
        provider, safe, builder, SafetySynthesisOptions{});
}

template<class Provider, class Builder>
    requires PredecessorProvider<Provider>
          && CommandWitnessProvider<Provider>
          && PolicyBuilder<Builder>
          && std::move_constructible<Builder>
          && std::same_as<
                 typename Provider::Set,
                 typename Builder::Set>
Result<typename Builder::Policy> synthesize_safety_controller(
    const Provider& provider,
    const typename Provider::Set& safe,
    Builder builder,
    SafetyWitnessStorage storage)
{
    return detail::synthesize_safety_controller_impl(
        provider, safe, builder, SafetySynthesisOptions{storage});
}

template<class Provider, class Builder>
    requires PredecessorProvider<Provider>
          && CommandWitnessProvider<Provider>
          && PolicyBuilder<Builder>
          && std::move_constructible<Builder>
          && std::same_as<
                 typename Provider::Set,
                 typename Builder::Set>
Result<typename Builder::Policy> synthesize_safety_controller(
    const Provider& provider,
    const typename Provider::Set& safe,
    Builder builder,
    SafetySynthesisOptions options)
{
    return detail::synthesize_safety_controller_impl(provider, safe, builder, options);
}

} // namespace symbolic

#include <symbolic/synthesis/safety_worklist.tpp>