#pragma once

#include <algorithm>
#include <bit>
#include <cfenv>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>

#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/core/error.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/execution/detail/openmp_chunks.hpp>
#include <symbolic/execution/openmp.hpp>
#include <symbolic/sets/detail/packed_state_set_word_writer.hpp>

namespace symbolic {

namespace detail {

struct IgnoreWitness {
    Result<void> operator()(StateId, CommandId) const {
        return Result<void>::success();
    }
};

template<>
inline constexpr bool witness_ignores_output<IgnoreWitness> = true;

[[nodiscard]]
inline Result<void> predecessor_candidate_error(Error error, StateId state)
{
    error.message += " [ExplicitPredecessor::compute: candidate "
        + std::to_string(state.value) + "]";
    return Result<void>::failure(std::move(error));
}

[[nodiscard]]
inline bool contains_successor_range(
    std::span<const PackedStateSet::Word> words, SuccessorRange range) noexcept
{
    using Word = PackedStateSet::Word;
    constexpr Word all = ~Word{0};
    const auto first_word = static_cast<std::size_t>(range.first.value / 64u);
    const auto last_word = static_cast<std::size_t>(range.last.value / 64u);
    const Word first_mask = all << (range.first.value % 64u);
    const Word last_mask = all >> (63u - range.last.value % 64u);

    if (first_word == last_word) {
        const Word mask = first_mask & last_mask;
        return (words[first_word] & mask) == mask;
    }

    if ((words[first_word] & first_mask) != first_mask ||
        (words[last_word] & last_mask) != last_mask) {
        return false;
    }

    const auto middle = words.subspan(first_word + 1, last_word - first_word - 1);
    return std::ranges::all_of(middle, [](Word word) { return word == all; });
}

struct ActiveCandidateCounts {
    std::uint64_t states = 0;
    std::size_t nonempty_words = 0;
};

[[nodiscard]]
inline ActiveCandidateCounts count_active_candidates(
    std::span<const PackedStateSet::Word> words) noexcept
{
    ActiveCandidateCounts counts;
    for (const auto word : words) {
        counts.states += static_cast<std::uint64_t>(std::popcount(word));
        counts.nonempty_words += (word != 0);
    }
    return counts;
}

// The remaining range has at least one nonempty word per remaining chunk.
[[nodiscard]]
inline std::size_t balanced_candidate_end(
    std::span<const PackedStateSet::Word> words,
    std::size_t begin,
    std::size_t chunks_left,
    ActiveCandidateCounts& remaining) noexcept
{
    if (chunks_left == 1) {
        return words.size();
    }

    const auto target = 1 + (remaining.states - 1) / chunks_left;
    std::uint64_t assigned = 0;
    auto end = begin;
    do {
        const auto word = words[end++];
        assigned += static_cast<std::uint64_t>(std::popcount(word));
        remaining.nonempty_words -= (word != 0);
    } while (assigned < target && remaining.nonempty_words >= chunks_left);

    remaining.states -= assigned;
    return end;
}

} // namespace detail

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
    return create(transitions, universe_reference, 1);
}

template<SuccessorProvider Transitions>
Result<ExplicitPredecessor<Transitions>>
ExplicitPredecessor<Transitions>::create(
    std::reference_wrapper<const Transitions> transitions,
    std::reference_wrapper<const Set> universe_reference,
    std::size_t worker_count)
{
    return create(transitions, universe_reference, PredecessorExecution{worker_count});
}

template<SuccessorProvider Transitions>
Result<ExplicitPredecessor<Transitions>>
ExplicitPredecessor<Transitions>::create(
    std::reference_wrapper<const Transitions> transitions,
    std::reference_wrapper<const Set> universe_reference,
    PredecessorExecution execution)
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

    if (execution.worker_count == 0) {
        return Result<ExplicitPredecessor>::failure(Error{
            ErrorCode::invalid_argument,
            "ExplicitPredecessor::create",
            "The worker count must be positive."
        });
    }

    switch (execution.backend) {
    case PredecessorBackend::cpp_threads:
        break;
    case PredecessorBackend::openmp:
        if (!openmp_available()) {
            return Result<ExplicitPredecessor>::failure({
                ErrorCode::unsupported_configuration, "ExplicitPredecessor::create",
                "Build with OPENMP=1 to select the OpenMP backend."
            });
        }
        break;
    default:
        return Result<ExplicitPredecessor>::failure({
            ErrorCode::invalid_argument, "ExplicitPredecessor::create",
            "Unknown predecessor backend."
        });
    }

    if (execution.witness_storage != ParallelWitnessStorage::per_pass &&
        execution.witness_storage != ParallelWitnessStorage::compact_reuse) {
        return Result<ExplicitPredecessor>::failure({
            ErrorCode::invalid_argument, "ExplicitPredecessor::create",
            "Unknown parallel witness storage."
        });
    }

    if (execution.candidate_partition != CandidatePartition::equal_words &&
        execution.candidate_partition != CandidatePartition::active_candidates) {
        return Result<ExplicitPredecessor>::failure({
            ErrorCode::invalid_argument, "ExplicitPredecessor::create",
            "Unknown candidate partition."
        });
    }

    execution.worker_count = std::min(execution.worker_count, universe.words().size());
    return Result<ExplicitPredecessor>::success(ExplicitPredecessor(provider, universe, execution));
}

template<SuccessorProvider Transitions>
Result<typename ExplicitPredecessor<Transitions>::Workspace>
ExplicitPredecessor<Transitions>::make_workspace() const
{
    using Output = Result<Workspace>;

    const auto failure = [](Error error) {
        error.message += " [ExplicitPredecessor::make_workspace]";
        return Output::failure(std::move(error));
    };

    try {
        auto first = transitions_->make_workspace();
        if (!first) {
            return failure(std::move(first).error());
        }

        Workspace workspace(transitions_, std::move(first).value());
        const auto worker_count = execution_.backend == PredecessorBackend::openmp
            ? detail::openmp_worker_limit(execution_.worker_count)
            : execution_.worker_count;
        workspace.additional_workspaces_.reserve(worker_count - 1);
        for (std::size_t worker = 1; worker < worker_count; ++worker) {
            auto next = transitions_->make_workspace();
            if (!next) {
                return failure(std::move(next).error());
            }
            workspace.additional_workspaces_.emplace_back(std::move(next).value());
        }
        return Output::success(std::move(workspace));
    } catch (const std::bad_alloc&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "ExplicitPredecessor::make_workspace",
            "Unable to allocate worker workspaces."
        });
    } catch (const std::length_error&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "ExplicitPredecessor::make_workspace",
            "Worker workspace count exceeds container capacity."
        });
    }
}

template<SuccessorProvider Transitions>
auto ExplicitPredecessor<Transitions>::describe_target(const Set& target) const noexcept -> TargetView
{
    TargetView view{target.words(), false};
    if constexpr (OrdinaryGridSubsetProvider<Transitions>) {
        const auto last = ordinary_state_count();
        if (execution_.full_grid_shortcut && last != 0 && (view.words.front() & 1u) == 0) {
            view.full_ordinary_grid = detail::contains_successor_range(view.words, {StateId{1}, StateId{last}});
        }
    }
    return view;
}

template<SuccessorProvider Transitions>
Result<CommandWitness> ExplicitPredecessor<Transitions>::find(
    StateId state,
    const Set& target,
    Workspace& workspace) const
{
    const auto state_count = ordinary_state_count();
    if (state.value > state_count) {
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

    return find_validated(
        state, describe_target(target), state_count, command_count(),
        workspace.transition_workspace_);
}

template<SuccessorProvider Transitions>
Result<CommandWitness> ExplicitPredecessor<Transitions>::find_validated(
    StateId state,
    const TargetView& target,
    std::uint64_t state_count,
    std::uint64_t count,
    typename Transitions::Workspace& workspace,
    std::uint64_t first_command) const
{
    const auto first_witness = [&](auto accepts) -> Result<CommandWitness> {
        for (std::uint64_t id = first_command; ; ++id) {
            const CommandId command{id};
            auto accepted = accepts(command);
            if (!accepted) {
                auto error = std::move(accepted).error();
                error.message += " [ExplicitPredecessor::find: state " + std::to_string(state.value)
                    + ", command " + std::to_string(id) + "]";
                return Result<CommandWitness>::failure(std::move(error));
            }
            if (accepted.value()) {
                return Result<CommandWitness>::success(CommandWitness{command});
            }
            if (id == count) {
                break; // Also terminates at UINT64_MAX.
            }
        }
        return Result<CommandWitness>::success(CommandWitness{});
    };
    if constexpr (OrdinaryGridSubsetProvider<Transitions>) {
        if (target.full_ordinary_grid) {
            return first_witness([&](CommandId command) {
                return transitions_->nonempty_within_ordinary_grid(state, command, workspace);
            });
        }
    }
    return first_witness([&](CommandId command) -> Result<bool> {
        auto started = transitions_->start(state, command, workspace);

        if (!started) {
            return Result<bool>::failure(std::move(started).error());
        }

        bool saw_successor = false;

        while (true) {
            if constexpr (RangeSuccessorProvider<Transitions>) {
                auto next = transitions_->next_range(workspace);
                if (!next) {
                    return Result<bool>::failure(std::move(next).error());
                }
                if (!next.value()) {
                    break;
                }
                const SuccessorRange range = *next.value();
                if (range.first.value > range.last.value ||
                    range.last.value > state_count) {
                    return Result<bool>::failure({
                        ErrorCode::internal_invariant_violation,
                        "ExplicitPredecessor::find",
                        "The transition provider returned invalid successor range ["
                            + std::to_string(range.first.value) + ", "
                            + std::to_string(range.last.value) + "]."
                    });
                }
                saw_successor = true;
                if (!detail::contains_successor_range(target.words, range)) {
                    return Result<bool>::success(false);
                }
            } else {
                auto next = transitions_->next(workspace);
                if (!next) {
                    return Result<bool>::failure(std::move(next).error());
                }
                if (!next.value()) {
                    break;
                }
                const StateId successor = *next.value();
                if (successor.value > state_count) {
                    return Result<bool>::failure({
                        ErrorCode::internal_invariant_violation,
                        "ExplicitPredecessor::find",
                        "The transition provider returned out-of-range successor "
                            + std::to_string(successor.value) + "."
                    });
                }
                saw_successor = true;
                const auto index = static_cast<std::size_t>(successor.value / 64u);
                const auto mask = Set::Word{1} << (successor.value % 64u);
                if ((target.words[index] & mask) == 0) {
                    return Result<bool>::success(false);
                }
            }
        }

        return Result<bool>::success(saw_successor);
    });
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
        detail::IgnoreWitness{});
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
    return compute_with_witnesses_impl<false>(target, candidates, output, workspace, on_witness);
}

template<SuccessorProvider Transitions>
template<class OnWitness>
    requires requires(OnWitness& callback,
                      const StateId& state,
                      const CommandId& command) {
        { callback(state, command) } -> std::same_as<Result<void>>;
    }
Result<void> ExplicitPredecessor<Transitions>::compute_decreasing_with_witnesses(
    const Set& target,
    Set& output,
    Workspace& workspace,
    OnWitness&& on_witness) const
{
    return compute_with_witnesses_impl<true>(target, target, output, workspace, on_witness);
}

template<SuccessorProvider Transitions>
template<bool PruneCommands, class OnWitness>
Result<void> ExplicitPredecessor<Transitions>::compute_with_witnesses_impl(
    const Set& target,
    const Set& candidates,
    Set& output,
    Workspace& workspace,
    OnWitness& on_witness) const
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

    detail::DenseCommandTable* hints = nullptr;
    if constexpr (PruneCommands) {
        if (!workspace.command_hints_) {
            constexpr auto operation = "ExplicitPredecessor::compute_decreasing_with_witnesses";
            const auto failure = [](const char* message) {
                return Result<void>::failure({ErrorCode::resource_exhausted, operation, message});
            };
            const auto states = ordinary_state_count();
            const auto commands = command_count();
            if (states >= detail::DenseCommandTable::max_entries(commands)) {
                return failure("The command hint table exceeds container capacity.");
            }
            try {
                workspace.command_hints_.emplace(detail::DenseCommandTable::zeroed(
                    static_cast<std::size_t>(states) + 1, commands));
            } catch (const std::bad_alloc&) {
                return failure("Unable to allocate command hints.");
            }
        }
        hints = &*workspace.command_hints_;
    }

    const auto target_view = describe_target(target);
    constexpr bool batch_output =
        detail::witness_ignores_output<std::remove_cvref_t<OnWitness>>;
    if constexpr (batch_output) {
        const auto workers = std::min(
            execution_.worker_count, workspace.additional_workspaces_.size() + 1);
        if (workers > 1) {
            return compute_batch<PruneCommands>(
                target_view, candidates, output, workspace, workers, hints, on_witness);
        }
    } else {
        output.clear();
    }

    workspace.last_worker_count_ = 1;
    return scan_words<batch_output, PruneCommands>(
        target_view, candidates.words(), output, 0, candidates.words().size(),
        workspace.transition_workspace_, hints, on_witness);
}

template<SuccessorProvider Transitions>
template<bool BatchOutput, bool PruneCommands, class OnWitness>
Result<void> ExplicitPredecessor<Transitions>::scan_words(
    const TargetView& target,
    std::span<const Set::Word> candidate_words,
    Set& output,
    std::size_t begin,
    std::size_t end,
    typename Transitions::Workspace& workspace,
    detail::DenseCommandTable* command_hints,
    OnWitness& on_witness) const
{
    const auto state_count = ordinary_state_count();
    const auto count = command_count();

    for (std::size_t word_index = begin; word_index < end; ++word_index) {
        auto remaining = candidate_words[word_index];
        Set::Word accepted = 0;

        while (remaining != 0) {
            const auto bit = static_cast<std::uint64_t>(
                std::countr_zero(remaining));

            const StateId state{
                static_cast<std::uint64_t>(word_index) * 64u + bit
            };

            auto first_command = std::uint64_t{1};
            if constexpr (PruneCommands) {
                first_command = std::max(first_command, command_hints->get(
                    static_cast<std::size_t>(state.value)).value);
            }
            auto witness = find_validated(
                state, target, state_count, count, workspace, first_command);

            if (!witness) {
                return detail::predecessor_candidate_error(std::move(witness).error(), state);
            }

            if (const auto& command = witness.value(); command) {
                if constexpr (PruneCommands) {
                    command_hints->set(static_cast<std::size_t>(state.value), *command);
                }
                accepted |= Set::Word{1} << bit;
                if constexpr (!BatchOutput) {
                    detail::PackedStateSetWordWriter::write(output, word_index, accepted);
                }

                auto reported = on_witness(state, *command);
                if (!reported) {
                    return detail::predecessor_candidate_error(std::move(reported).error(), state);
                }
            }

            // Remove the lowest remaining set bit.
            remaining &= remaining - Set::Word{1};
        }
        if constexpr (BatchOutput) {
            // Also overwrite zero candidate words to clear stale output bits.
            detail::PackedStateSetWordWriter::write(output, word_index, accepted);
        }
    }

    return Result<void>::success();
}

template<SuccessorProvider Transitions>
template<bool PruneCommands, class OnWitness>
Result<void> ExplicitPredecessor<Transitions>::compute_batch(
    const TargetView& target,
    const Set& candidates,
    Set& output,
    Workspace& workspace,
    std::size_t worker_count,
    detail::DenseCommandTable* hints,
    OnWitness& on_witness) const
{
    const auto candidate_words = candidates.words();
    detail::ActiveCandidateCounts remaining;
    if (execution_.candidate_partition == CandidatePartition::active_candidates) {
        remaining = detail::count_active_candidates(candidate_words);
        worker_count = std::min(worker_count, remaining.nonempty_words);
    } else {
        const auto nonzero = [](Set::Word word) { return word != 0; };
        const auto first = std::ranges::find_if(candidate_words, nonzero);
        if (first == candidate_words.end() ||
            std::find_if(first + 1, candidate_words.end(), nonzero) == candidate_words.end()) {
            worker_count = 1;
        }
    }
    if (worker_count <= 1) {
        workspace.last_worker_count_ = 1;
        return scan_words<true, PruneCommands>(
            target, candidate_words, output, 0, candidate_words.size(),
            workspace.transition_workspace_, hints, on_witness);
    }

    constexpr bool report_witnesses =
        !std::same_as<std::remove_cvref_t<OnWitness>, detail::IgnoreWitness>;
    const bool reuse_witnesses =
        execution_.witness_storage == ParallelWitnessStorage::compact_reuse;
    struct Chunk {
        std::size_t begin;
        std::size_t end;
        std::optional<Error> error;
        std::exception_ptr exception;
        std::vector<CommandId> commands;
    };

    // A positive workload sums to zero only when all 2^64 state bits
    // are set. Equal word ranges already balance that case.
    const bool balance_active_candidates = remaining.states != 0;
    const std::size_t words_per_worker = candidate_words.size() / worker_count;
    const std::size_t extra_words = candidate_words.size() % worker_count;
    constexpr auto operation = "ExplicitPredecessor::compute";

    try {
        if constexpr (report_witnesses && !PruneCommands) {
            auto& buffers = workspace.witness_buffers_;
            if (reuse_witnesses && buffers.size() < worker_count) {
                buffers.reserve(worker_count);
                const auto commands = command_count();
                while (buffers.size() < worker_count) {
                    buffers.emplace_back(detail::DenseCommandTable::zeroed(0, commands));
                }
            }
        }

        std::vector<Chunk> chunks;
        chunks.reserve(worker_count);
        std::size_t begin = 0;
        for (std::size_t index = 0; index < worker_count; ++index) {
            const auto end = balance_active_candidates
                ? detail::balanced_candidate_end(
                    candidate_words, begin, worker_count - index, remaining)
                : begin + words_per_worker + (index < extra_words);
            chunks.push_back(Chunk{begin, end, {}, {}, {}});
            begin = end;
        }

        const auto run = [&](std::size_t index, const std::fenv_t* environment) noexcept {
            auto& chunk = chunks[index];
            try {
                if (environment != nullptr && std::fesetenv(environment) != 0) {
                    chunk.error.emplace(Error{
                        ErrorCode::backend_failure, operation,
                        "Unable to initialize a worker's floating-point environment."
                    });
                    return;
                }

                auto& local = index == 0
                    ? workspace.transition_workspace_
                    : workspace.additional_workspaces_[index - 1];
                // The word ranges give each worker disjoint states in the hint table.
                const auto scan = [&](auto collect) {
                    return scan_words<true, PruneCommands>(
                        target, candidate_words, output, chunk.begin,
                        chunk.end, local, hints, collect);
                };
                auto result = [&] {
                    if constexpr (report_witnesses) {
                        if (!reuse_witnesses) {
                            return scan([&chunk](StateId, CommandId command) {
                                chunk.commands.push_back(command);
                                return Result<void>::success();
                            });
                        }
                        if constexpr (!PruneCommands) {
                            return workspace.witness_buffers_[index].visit_entries([&](auto& entries) {
                                using Entry = typename std::remove_reference_t<decltype(entries)>::value_type;
                                // Update the append cursor on the worker's stack
                                // and return the storage to the workspace afterward.
                                auto local_entries = std::move(entries);
                                local_entries.clear();
                                try {
                                    auto scanned = scan([&local_entries](StateId, CommandId command) {
                                        local_entries.push_back(static_cast<Entry>(command.value));
                                        return Result<void>::success();
                                    });
                                    entries = std::move(local_entries);
                                    return scanned;
                                } catch (...) {
                                    entries = std::move(local_entries);
                                    throw;
                                }
                            });
                        }
                    }
                    // For pruned compact scans, accepted commands already
                    // go into the state-indexed hint table.
                    return scan(detail::IgnoreWitness{});
                }();
                if (!result) {
                    chunk.error.emplace(std::move(result).error());
                }
            } catch (...) {
                chunk.exception = std::current_exception();
            }
        };

        if (execution_.backend == PredecessorBackend::openmp) {
            auto team = detail::run_openmp_chunks(worker_count, worker_count,
                [&](std::size_t index) noexcept { run(index, nullptr); });
            if (!team) {
                return Result<void>::failure(std::move(team).error());
            }
            workspace.last_worker_count_ = team.value();
        } else {
            std::fenv_t environment{};
            if (std::fegetenv(&environment) != 0) {
                return Result<void>::failure({
                    ErrorCode::backend_failure, operation,
                    "Unable to read the caller's floating-point environment."
                });
            }
            std::vector<std::jthread> workers;
            workers.reserve(worker_count - 1);
            for (std::size_t index = 1; index < worker_count; ++index) {
                workers.emplace_back(run, index, &environment);
            }
            run(0, nullptr);
            workspace.last_worker_count_ = worker_count;
        }

        // All workers have finished before output or callbacks are read.

        const auto accepted_words = output.words();
        for (std::size_t worker = 0; worker < chunks.size(); ++worker) {
            auto& chunk = chunks[worker];
            if (chunk.exception) {
                std::rethrow_exception(chunk.exception);
            }
            if (chunk.error) {
                return Result<void>::failure(std::move(*chunk.error));
            }

            if constexpr (report_witnesses) {
                // Packed output supplies the state IDs in scan order.
                const auto replay = [&](auto read_command) -> Result<void> {
                    for (std::size_t index = chunk.begin; index < chunk.end; ++index) {
                        auto remaining = accepted_words[index];
                        while (remaining != 0) {
                            const StateId state{
                                static_cast<std::uint64_t>(index) * 64u +
                                static_cast<std::uint64_t>(std::countr_zero(remaining))
                            };
                            auto reported = on_witness(state, read_command(state));
                            if (!reported) {
                                return detail::predecessor_candidate_error(
                                    std::move(reported).error(), state);
                            }
                            remaining &= remaining - Set::Word{1};
                        }
                    }
                    return Result<void>::success();
                };

                const auto replay_sequence = [&](const auto& entries) {
                    return replay([entry = entries.begin()](StateId) mutable {
                        return CommandId{*entry++};
                    });
                };

                auto replayed = [&] {
                    if (!reuse_witnesses) {
                        return replay_sequence(chunk.commands);
                    }
                    if constexpr (PruneCommands) {
                        return std::as_const(*hints).visit_entries([&](const auto& entries) {
                            return replay([&entries](StateId state) {
                                return CommandId{entries[static_cast<std::size_t>(state.value)]};
                            });
                        });
                    } else {
                        return std::as_const(workspace.witness_buffers_[worker])
                            .visit_entries(replay_sequence);
                    }
                }();
                if (!replayed) {
                    return replayed;
                }
            }
        }
        return Result<void>::success();
    } catch (const std::bad_alloc&) {
        return Result<void>::failure({
            ErrorCode::resource_exhausted, operation,
            "Unable to allocate parallel predecessor storage."
        });
    } catch (const std::length_error&) {
        return Result<void>::failure({
            ErrorCode::resource_exhausted, operation,
            "Parallel predecessor storage exceeds container capacity."
        });
    } catch (const std::system_error& error) {
        return Result<void>::failure({
            ErrorCode::backend_failure, operation, error.what()
        });
    }
}

} // namespace symbolic
