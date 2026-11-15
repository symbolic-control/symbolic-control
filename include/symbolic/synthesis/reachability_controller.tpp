#pragma once

#include <concepts>
#include <cstdint>
#include <string>
#include <utility>

#include <symbolic/synthesis/reachability_controller.hpp>
#include <symbolic/core/error.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>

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
Result<typename Builder::Policy> synthesize_reachability_controller(
    const Provider& provider,
    const typename Provider::Set& target,
    const typename Provider::Set& admissible,
    Builder builder)
{
    using Policy = typename Builder::Policy;

    const auto failure = [](ErrorCode code, std::string message) {
        return Result<Policy>::failure(Error{
            code,
            "synthesize_reachability_controller",
            std::move(message)
        });
    };

    const auto propagate = [](Error error, std::string context) {
        error.message +=
            " [synthesize_reachability_controller: " + context + "]";

        return Result<Policy>::failure(std::move(error));
    };

    if (!target.compatible_with(admissible)
        || !provider.compatible_with(target)
        || !provider.compatible_with(admissible)
        || !builder.compatible_with(target)
        || !builder.compatible_with(admissible)) {
        return failure(
            ErrorCode::incompatible_configuration,
            "The target, admissible set, provider, and builder must share a universe.");
    }

    const auto state_count = provider.ordinary_state_count();
    const auto command_count = provider.command_count();
    const auto builder_command_count = builder.command_count();

    if (target.ordinary_state_count() != state_count
        || admissible.ordinary_state_count() != state_count
        || builder.ordinary_state_count() != state_count) {
        return failure(
            ErrorCode::incompatible_configuration,
            "The sets, provider, and builder must have matching state counts.");
    }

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

    auto contains_outside = admissible.contains(outside_state);

    if (!contains_outside) {
        return propagate(
            std::move(contains_outside).error(),
            "validating admissible states");
    }

    if (contains_outside.value()) {
        return failure(
            ErrorCode::invalid_argument,
            "The admissible set must exclude outside_state.");
    }

    auto builder_empty = builder.recorded_domain().is_empty();

    if (!builder_empty) {
        return propagate(
            std::move(builder_empty).error(),
            "validating the empty builder");
    }

    if (!builder_empty.value()) {
        return failure(
            ErrorCode::invalid_argument,
            "The policy builder must have no recorded decisions.");
    }

    auto current_result = provider.make_empty_set();

    if (!current_result) {
        return propagate(
            std::move(current_result).error(),
            "creating the winning-domain buffer");
    }

    auto current = std::move(current_result).value();

    // R_0 = target intersection admissible.
    auto initialized = current.assign_intersection(target, admissible);

    if (!initialized) {
        return propagate(
            std::move(initialized).error(),
            "forming the admissible target");
    }

    auto empty = current.is_empty();

    if (!empty) {
        return propagate(
            std::move(empty).error(),
            "checking the admissible target");
    }

    // With nonempty-successor semantics, Pre(empty) is empty.
    if (empty.value()) {
        return std::move(builder).finish(current);
    }

    auto marked = builder.mark_terminal(current);

    if (!marked) {
        return propagate(
            std::move(marked).error(),
            "marking the admissible target terminal");
    }

    auto all_terminal = current.equals(admissible);

    if (!all_terminal) {
        return propagate(
            std::move(all_terminal).error(),
            "checking terminal coverage");
    }

    if (all_terminal.value()) {
        return std::move(builder).finish(current);
    }

    auto layer_result = provider.make_empty_set();

    if (!layer_result) {
        return propagate(
            std::move(layer_result).error(),
            "creating the layer buffer");
    }

    auto layer = std::move(layer_result).value();
    auto workspace_result = provider.make_workspace();

    if (!workspace_result) {
        return propagate(
            std::move(workspace_result).error(),
            "creating the provider workspace");
    }

    auto workspace = std::move(workspace_result).value();

    auto candidates_result = provider.make_empty_set();
    if (!candidates_result) {
        return propagate(
            std::move(candidates_result).error(),
            "creating the candidate buffer");
    }
    auto candidates = std::move(candidates_result).value();

    const auto record_witness = [&builder, command_count](
        StateId state, CommandId command)
    {
        if (command.value == 0 || command.value > command_count) {
            return Result<void>::failure(Error{
                ErrorCode::internal_invariant_violation,
                "synthesize_reachability_controller",
                "The witness provider returned an invalid command at state "
                    + std::to_string(state.value) + "."
            });
        }

        auto recorded = builder.record_command(state, command);
        if (!recorded) {
            recorded.error().message +=
                " [synthesize_reachability_controller: recording command "
                + std::to_string(command.value)
                + " at state " + std::to_string(state.value) + "]";
        }
        return recorded;
    };

    constexpr bool emits_witnesses = requires {
        {
            provider.compute_with_witnesses(
                current, candidates, layer, workspace, record_witness)
        } -> std::same_as<Result<void>>;
    };

    for (;;) {
        auto difference = candidates.assign_difference(admissible, current);
        if (!difference) {
            return propagate(
                std::move(difference).error(),
                "selecting states that still need a decision");
        }

        auto candidates_empty = candidates.is_empty();
        if (!candidates_empty) {
            return propagate(
                std::move(candidates_empty).error(),
                "checking the remaining candidates");
        }
        if (candidates_empty.value()) {
            return std::move(builder).finish(current);
        }

        // The successor target remains fixed while recording the layer.
        auto computed = [&] {
            if constexpr (emits_witnesses) {
                return provider.compute_with_witnesses(
                    current, candidates, layer, workspace, record_witness);
            } else {
                return provider.compute(current, candidates, layer, workspace);
            }
        }();

        if (!computed) {
            return propagate(
                std::move(computed).error(),
                "computing a predecessor layer");
        }

        auto layer_empty = layer.is_empty();

        if (!layer_empty) {
            return propagate(
                std::move(layer_empty).error(),
                "checking the new layer");
        }

        if (layer_empty.value()) {
            return std::move(builder).finish(current);
        }

        if constexpr (!emits_witnesses) {
            // Providers with only compute() and find() use two passes.
            std::uint64_t id = 0;
            while (id < state_count) {
                ++id;
                const StateId state{id};

                auto discovered = layer.contains(state);
                if (!discovered) {
                    return propagate(
                        std::move(discovered).error(),
                        "checking layer membership at state "
                            + std::to_string(id));
                }
                if (!discovered.value()) {
                    continue;
                }

                auto witness = provider.find(state, current, workspace);
                if (!witness) {
                    return propagate(
                        std::move(witness).error(),
                        "finding a progress command at state "
                            + std::to_string(id));
                }


            if (!witness.value().has_value()) {
                return failure(
                    ErrorCode::internal_invariant_violation,
                    "Newly winning state " + std::to_string(id)
                        + " has no command leading into the previous winning domain.");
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

        // Expand only after recording all commands against the old domain.
        auto united = current.assign_union(current, layer);

        if (!united) {
            return propagate(
                std::move(united).error(),
                "expanding the winning domain");
        }
    }
}

} // namespace symbolic