#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/core/error.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>

namespace symbolic {

template<SuccessorProvider Transitions>
ExplicitPredecessor<Transitions>::Workspace::Workspace(
    const Transitions* transitions,
    typename Transitions::Workspace transition_workspace)
    : transitions_(transitions),
      transition_workspace_(std::move(transition_workspace))
{
}

template<SuccessorProvider Transitions>
Result<ExplicitPredecessor<Transitions>>
ExplicitPredecessor<Transitions>::create(
    std::reference_wrapper<const Transitions> transitions,
    std::reference_wrapper<const Set> universe_reference)
{
    const auto& provider = transitions.get();
    const auto& universe = universe_reference.get();

    if (provider.ordinary_state_count()
        != universe.ordinary_state_count()) {
        return Result<ExplicitPredecessor>::failure(Error{
            ErrorCode::dimension_mismatch,
            "ExplicitPredecessor::create",
            "The transition provider and universe have different state counts."
        });
    }

    if (provider.command_count() == 0) {
        return Result<ExplicitPredecessor>::failure(Error{
            ErrorCode::invalid_argument,
            "ExplicitPredecessor::create",
            "The transition provider must have at least one command."
        });
    }

    return Result<ExplicitPredecessor>::success(
        ExplicitPredecessor(provider, universe));
}

template<SuccessorProvider Transitions>
Result<typename ExplicitPredecessor<Transitions>::Workspace>
ExplicitPredecessor<Transitions>::make_workspace() const
{
    auto result = transitions_->make_workspace();

    if (!result) {
        auto error = std::move(result).error();
        error.message += " [ExplicitPredecessor::make_workspace]";

        return Result<Workspace>::failure(std::move(error));
    }

    return Result<Workspace>::success(
        Workspace(transitions_, std::move(result).value()));
}

template<SuccessorProvider Transitions>
Result<CommandWitness> ExplicitPredecessor<Transitions>::find(
    StateId state,
    const Set& target,
    Workspace& workspace) const
{
    if (state.value > ordinary_state_count()) {
        return Result<CommandWitness>::failure(Error{
            ErrorCode::invalid_identifier,
            "ExplicitPredecessor::find",
            "State identifier exceeds ordinary_state_count()."
        });
    }

    if (!compatible_with(target)) {
        return Result<CommandWitness>::failure(Error{
            ErrorCode::incompatible_configuration,
            "ExplicitPredecessor::find",
            "The target set is incompatible with the predecessor universe."
        });
    }

    if (workspace.transitions_ != transitions_) {
        return Result<CommandWitness>::failure(Error{
            ErrorCode::incompatible_configuration,
            "ExplicitPredecessor::find",
            "The workspace belongs to a different transition-provider instance."
        });
    }

    const auto failure = [state](Error error, CommandId command) {
        error.message += " [ExplicitPredecessor::find: state "
            + std::to_string(state.value)
            + ", command "
            + std::to_string(command.value)
            + "]";

        return Result<CommandWitness>::failure(std::move(error));
    };

    const auto count = command_count();

    // create() establishes a positive count.
    // Break before incrementing the final command to avoid overflow.
    for (std::uint64_t id = 1; ; ++id) {
        const CommandId command{id};

        auto started = transitions_->start(
            state,
            command,
            workspace.transition_workspace_);

        if (!started) {
            return failure(std::move(started).error(), command);
        }

        bool saw_successor = false;
        bool all_in_target = true;

        while (true) {
            auto next = transitions_->next(
                workspace.transition_workspace_);

            if (!next) {
                return failure(std::move(next).error(), command);
            }

            if (!next.value().has_value()) {
                break;
            }

            const StateId successor = *next.value();

            if (successor.value > ordinary_state_count()) {
                return failure(Error{
                    ErrorCode::internal_invariant_violation,
                    "ExplicitPredecessor::find",
                    "The transition provider returned out-of-range successor "
                        + std::to_string(successor.value) + "."
                }, command);
            }

            saw_successor = true;

            auto contained = target.contains(successor);

            if (!contained) {
                return failure(
                    std::move(contained).error(),
                    command);
            }

            if (!contained.value()) {
                all_in_target = false;
                break;
            }
        }

        // Accept only after successful exhaustion of a nonempty traversal.
        if (saw_successor && all_in_target) {
            return Result<CommandWitness>::success(
                CommandWitness{command});
        }

        if (id == count) {
            break;
        }
    }

    // Successful negative result: no command satisfies the condition.
    return Result<CommandWitness>::success(CommandWitness{});
}

template<SuccessorProvider Transitions>
Result<void> ExplicitPredecessor<Transitions>::compute(
    const Set& target,
    const Set& candidates,
    Set& output,
    Workspace& workspace) const
{
    return compute_with_witnesses(
        target, candidates, output, workspace,
        [](StateId, CommandId) { return Result<void>::success(); });
}

template<SuccessorProvider Transitions>
template<class OnWitness>
    requires requires(OnWitness& callback,
                      const StateId& state,
                      const CommandId& command) {
        { callback(state, command) } -> std::same_as<Result<void>>;
    }
Result<void> ExplicitPredecessor<Transitions>::compute_with_witnesses(
    const Set& target,
    const Set& candidates,
    Set& output,
    Workspace& workspace,
    OnWitness&& on_witness) const
{
    if (!compatible_with(target)
        || !compatible_with(candidates)
        || !compatible_with(output)) {
        return Result<void>::failure(Error{
            ErrorCode::incompatible_configuration,
            "ExplicitPredecessor::compute",
            "All sets must be compatible with the predecessor universe."
        });
    }

    if (std::addressof(output) == std::addressof(target)
        || std::addressof(output) == std::addressof(candidates)) {
        return Result<void>::failure(Error{
            ErrorCode::invalid_argument,
            "ExplicitPredecessor::compute",
            "Output must be distinct from target and candidates."
        });
    }

    if (workspace.transitions_ != transitions_) {
        return Result<void>::failure(Error{
            ErrorCode::incompatible_configuration,
            "ExplicitPredecessor::compute",
            "The workspace belongs to a different transition-provider instance."
        });
    }

    const auto failure = [](Error error, StateId state) {
        error.message += " [ExplicitPredecessor::compute: candidate "
            + std::to_string(state.value)
            + "]";

        return Result<void>::failure(std::move(error));
    };

    // Validation failures above leave output unchanged.
    output.clear();

    const auto words = candidates.words();

    for (std::size_t word_index = 0;
         word_index < words.size();
         ++word_index) {
        auto remaining = words[word_index];

        while (remaining != 0) {
            const auto bit = static_cast<std::uint64_t>(
                std::countr_zero(remaining));

            const StateId state{
                static_cast<std::uint64_t>(word_index) * 64u + bit
            };

            auto witness = find(state, target, workspace);

            if (!witness) {
                return failure(std::move(witness).error(), state);
            }

            if (const auto& command = witness.value(); command) {
                auto inserted = output.set(state);

                if (!inserted) {
                    return failure(std::move(inserted).error(), state);
                }

                auto reported = on_witness(state, *command);
                if (!reported) {
                    return failure(std::move(reported).error(), state);
                }
            }

            // Remove the lowest remaining set bit.
            remaining &= remaining - Set::Word{1};
        }
    }

    return Result<void>::success();
}

} // namespace symbolic