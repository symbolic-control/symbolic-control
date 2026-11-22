#pragma once

#include <algorithm>
#include <functional>
#include <limits>
#include <memory_resource>
#include <new>
#include <string>
#include <utility>
#include <vector>

#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/synthesis/reachability_controller.hpp>
#include <symbolic/transitions/reverse_transition_index.hpp>

namespace symbolic::detail {

template<class Transitions, class Builder>
Result<typename Builder::Policy> synthesize_reachability_controller_worklist_impl(
    const Transitions& transitions,
    const PackedStateSet& target,
    const PackedStateSet& admissible,
    Builder& builder,
    WorklistOptions options)
{
    using Return = Result<typename Builder::Policy>;
    using Id = ReverseTransitionIndex::Id;
    constexpr auto operation = "synthesize_reachability_controller_worklist";
    if (options.indexing != WorklistIndexing::full &&
        options.indexing != WorklistIndexing::admissible_only) {
        return Return::failure({
            ErrorCode::invalid_argument, operation, "Unknown worklist indexing."
        });
    }

    auto predecessor_result = ExplicitPredecessor<Transitions>::create(
        std::cref(transitions), std::cref(admissible));
    if (!predecessor_result) {
        return Return::failure(std::move(predecessor_result).error());
    }
    const auto& predecessor = predecessor_result.value();
    if (options.max_bytes == 0) {
        return synthesize_reachability_controller(
            predecessor, target, admissible, std::move(builder));
    }

    auto validated = detail::validate_reachability_synthesis(
        predecessor, target, admissible, builder);
    if (!validated) {
        return Return::failure(std::move(validated).error());
    }

    try {
        auto domain_result = admissible.make_empty();
        if (!domain_result) {
            return Return::failure(std::move(domain_result).error());
        }
        auto domain = std::move(domain_result).value();
        auto initialized = domain.assign_intersection(target, admissible);
        if (!initialized) {
            return Return::failure(std::move(initialized).error());
        }
        auto empty = domain.is_empty();
        if (!empty) {
            return Return::failure(std::move(empty).error());
        }
        if (empty.value()) {
            return std::move(builder).finish(domain);
        }
        auto all_terminal = domain.equals(admissible);
        if (!all_terminal) {
            return Return::failure(std::move(all_terminal).error());
        }
        if (all_terminal.value()) {
            auto marked = builder.mark_terminal(domain);
            if (!marked) {
                return Return::failure(std::move(marked).error());
            }
            return std::move(builder).finish(domain);
        }

        struct Choice {
            Id state;
            Id command;
        };

        WorklistMemory memory(options.max_bytes);
        const WorklistStateMap state_map(
            admissible, options.indexing == WorklistIndexing::admissible_only, memory);
        std::pmr::vector<Choice> queue(&memory);
        if (state_map.size() > queue.max_size()) {
            throw WorklistDoesNotFit{};
        }
        std::size_t terminal_count = 0;
        {
            auto index_result = detail::make_reverse_transition_index(
                transitions, state_map, domain.words(), memory, options.index_worker_count);
            if (!index_result) {
                return Return::failure(std::move(index_result).error());
            }
            auto& index = index_result.value();
            const auto state_count = index.offsets.size() - 1;
            const auto command_count = static_cast<Id>(transitions.command_count());

            for (std::size_t state = 1; state <= state_count; ++state) {
                if (contains_packed_state(domain.words(), state_map.state_at(state).value)) {
                    queue.push_back({static_cast<Id>(state), 0});
                }
            }
            terminal_count = queue.size();

            constexpr auto undiscovered = std::numeric_limits<Id>::max();
            std::pmr::vector<Id> positions(state_count, undiscovered, &memory);
            std::size_t current = 0;
            while (current < queue.size()) {
                const auto layer_end = queue.size();
                for (; current < layer_end; ++current) {
                    for (const auto pair : index.incoming(queue[current].state)) {
                        if (--index.remaining[pair] != 0) {
                            continue;
                        }

                        const auto source = pair / command_count;
                        const auto command = pair % command_count + 1;
                        auto& position = positions[source];
                        if (position == undiscovered) {
                            position = static_cast<Id>(queue.size());
                            queue.push_back({source + 1, command});
                        } else if (position >= layer_end) {
                            // Keep the smallest command discovered in this layer.
                            auto& best = queue[position].command;
                            best = std::min(best, command);
                        }
                    }
                }
            }
        }

        // Budgeted storage is complete before writing any policy decisions.
        auto marked = builder.mark_terminal(domain);
        if (!marked) {
            return Return::failure(std::move(marked).error());
        }
        for (std::size_t i = terminal_count; i < queue.size(); ++i) {
            const auto [row, command] = queue[i];
            const auto state = state_map.state_at(row);
            auto included = domain.set(state);
            if (!included) {
                return Return::failure(std::move(included).error());
            }
            auto recorded = builder.record_command(state, CommandId{command});
            if (!recorded) {
                auto error = std::move(recorded).error();
                error.message += " [synthesize_reachability_controller_worklist: state "
                    + std::to_string(state.value) + ", command " + std::to_string(command) + "]";
                return Return::failure(std::move(error));
            }
        }
        return std::move(builder).finish(domain);
    } catch (const WorklistDoesNotFit&) {
        if (!options.allow_fallback) {
            return Return::failure({
                ErrorCode::resource_exhausted, operation,
                "The reverse index or worklist exceeds its budget or ID capacity."
            });
        }
        return synthesize_reachability_controller(
            predecessor, target, admissible, std::move(builder));
    } catch (const std::bad_alloc&) {
        return Return::failure(Error{
            ErrorCode::resource_exhausted,
            "synthesize_reachability_controller_worklist",
            "Cannot allocate storage for indexed reachability synthesis."
        });
    }
}

} // namespace symbolic::detail

namespace symbolic {

template<SuccessorProvider Transitions, PolicyBuilder Builder>
    requires std::same_as<typename Builder::Set, PackedStateSet>
          && std::move_constructible<Builder>
Result<typename Builder::Policy> synthesize_reachability_controller_worklist(
    const Transitions& transitions,
    const PackedStateSet& target,
    const PackedStateSet& admissible,
    Builder builder,
    std::size_t max_worklist_bytes)
{
    return detail::synthesize_reachability_controller_worklist_impl(
        transitions, target, admissible, builder, WorklistOptions{max_worklist_bytes});
}

template<SuccessorProvider Transitions, PolicyBuilder Builder>
    requires std::same_as<typename Builder::Set, PackedStateSet>
          && std::move_constructible<Builder>
Result<typename Builder::Policy> synthesize_reachability_controller_worklist(
    const Transitions& transitions,
    const PackedStateSet& target,
    const PackedStateSet& admissible,
    Builder builder,
    WorklistOptions options)
{
    return detail::synthesize_reachability_controller_worklist_impl(
        transitions, target, admissible, builder, options);
}

} // namespace symbolic
