#pragma once

#include <algorithm>
#include <exception>
#include <optional>
#include <string>
#include <utility>

#include <symbolic/execution/detail/openmp_chunks.hpp>
#include <symbolic/execution/openmp.hpp>
#include <symbolic/transitions/reverse_transition_index.hpp>

namespace symbolic::detail {

struct ReverseIndexStage {
    ReverseIndexStage(std::size_t first_row, std::size_t last_row, WorklistMemory& memory)
        : first(first_row), last(last_row), successors(&memory) {}

    std::size_t first;
    std::size_t last;
    std::pmr::vector<ReverseTransitionIndex::Id> successors;
    std::optional<Error> error;
    std::exception_ptr exception;
    bool budget_exceeded = false;
};

template<SuccessorProvider Transitions>
Result<void> stage_reverse_rows(
    const Transitions& transitions,
    const WorklistStateMap& state_map,
    std::span<const PackedStateSet::Word> terminal,
    std::span<ReverseTransitionIndex::Id> remaining,
    ReverseIndexStage& part)
{
    using Id = ReverseTransitionIndex::Id;
    using Return = Result<void>;
    const auto states = transitions.ordinary_state_count();
    const auto commands = transitions.command_count();
    const auto row_count = state_map.size();

    auto workspace_result = transitions.make_workspace();
    if (!workspace_result) {
        auto error = std::move(workspace_result).error();
        error.message += " [make_reverse_transition_index: creating workspace]";
        return Return::failure(std::move(error));
    }
    auto workspace = std::move(workspace_result).value();
    auto& staged = part.successors;

    for (std::size_t row = part.first; row < part.last; ++row) {
        const auto source = row + 1;
        const auto state = state_map.state_at(source).value;
        if (!state_map.row_is_admissible(source)
            || (!terminal.empty() && contains_packed_state(terminal, state))) {
            continue;
        }

        const auto pair_start = row * static_cast<std::size_t>(commands);
        for (std::uint64_t command = 1; command <= commands; ++command) {
            const auto failure = [state, command](Error error) {
                error.message += " [make_reverse_transition_index: state "
                    + std::to_string(state) + ", command "
                    + std::to_string(command) + "]";
                return Return::failure(std::move(error));
            };

            auto started = transitions.start(StateId{state}, CommandId{command}, workspace);
            if (!started) {
                return failure(std::move(started).error());
            }

            const auto begin = staged.size();
            for (;;) {
                auto next = transitions.next(workspace);
                if (!next) {
                    return failure(std::move(next).error());
                }
                if (!next.value()) {
                    break;
                }

                const auto successor = next.value()->value;
                if (successor > states) {
                    return failure(Error{
                        ErrorCode::internal_invariant_violation,
                        "make_reverse_transition_index",
                        "Successor " + std::to_string(successor) + " is out of range."
                    });
                }
                const auto successor_row = state_map.row_of(StateId{successor});
                if (successor_row == 0) {
                    staged.resize(begin);
                    break;
                }
                if (staged.size() - begin == row_count) {
                    return failure(Error{
                        ErrorCode::internal_invariant_violation,
                        "make_reverse_transition_index",
                        "A transition has more successors than ordinary states."
                    });
                }
                if (staged.size() == staged.max_size()) {
                    throw WorklistDoesNotFit{};
                }
                staged.push_back(static_cast<Id>(successor_row));
            }

            const auto pair = pair_start + static_cast<std::size_t>(command - 1);
            remaining[pair] = static_cast<Id>(staged.size() - begin);
        }
    }

    return Return::success();
}

// Counts and scatters the already certified edges in ascending source order.
inline void assemble_reverse_index(
    ReverseTransitionIndex& index,
    std::span<const ReverseIndexStage> parts,
    std::size_t commands)
{
    std::size_t edges = 0;
    for (const auto& part : parts) {
        if (part.successors.size() > index.pairs.max_size() - edges) {
            throw WorklistDoesNotFit{};
        }
        edges += part.successors.size();
        for (const auto successor : part.successors) {
            ++index.offsets[successor];
        }
    }
    if (edges == 0) {
        return;
    }

    for (std::size_t i = 1; i < index.offsets.size(); ++i) {
        index.offsets[i] += index.offsets[i - 1];
    }
    index.pairs.resize(edges);
    // The offsets finish as the start of the next row. Shift them back
    // after scatter to reuse their storage for the final index.
    for (const auto& part : parts) {
        std::size_t edge = 0;
        const auto last = part.last * commands;
        for (std::size_t pair = part.first * commands; pair < last; ++pair) {
            const auto end = edge + index.remaining[pair];
            for (; edge < end; ++edge) {
                const auto successor = part.successors[edge];
                index.pairs[index.offsets[successor - 1]++] =
                    static_cast<ReverseTransitionIndex::Id>(pair);
            }
        }
    }
    std::move_backward(index.offsets.begin(), index.offsets.end() - 1, index.offsets.end());
    index.offsets.front() = 0;
}

template<SuccessorProvider Transitions>
Result<ReverseTransitionIndex> make_reverse_transition_index(
    const Transitions& transitions,
    const WorklistStateMap& state_map,
    std::span<const PackedStateSet::Word> terminal,
    WorklistMemory& memory,
    std::size_t worker_count)
{
    using Index = ReverseTransitionIndex;
    using Id = Index::Id;
    using Return = Result<Index>;
    constexpr auto operation = "make_reverse_transition_index";
    if (worker_count == 0) {
        return Return::failure({
            ErrorCode::invalid_argument, operation, "The index worker count must be positive."
        });
    }
    if (worker_count > 1 && !openmp_available()) {
        return Return::failure({
            ErrorCode::unsupported_configuration, operation, "Build with OPENMP=1 for parallel indexing."
        });
    }

    Index index(memory);
    const auto commands = transitions.command_count();
    const auto max_pairs = std::min<std::uint64_t>(
        std::numeric_limits<Id>::max(), index.remaining.max_size());
    const auto rows = state_map.size();
    if (rows > index.offsets.max_size() - 1 || rows > max_pairs / commands) {
        throw WorklistDoesNotFit{};
    }

    const auto row_count = static_cast<std::size_t>(rows);
    index.offsets.resize(row_count + 1);
    index.remaining.resize(static_cast<std::size_t>(rows * commands));
    const auto workers = worker_count == 1
        ? worker_count : openmp_worker_limit(std::min(row_count, worker_count));
    if (workers <= 1) {
        ReverseIndexStage part{0, row_count, memory};
        auto staged = stage_reverse_rows(transitions, state_map, terminal, index.remaining, part);
        if (!staged) {
            return Return::failure(std::move(staged).error());
        }
        assemble_reverse_index(index, std::span{&part, 1}, static_cast<std::size_t>(commands));
        return Return::success(std::move(index));
    }

    std::pmr::vector<ReverseIndexStage> parts(&memory);
    parts.reserve(workers);
    std::size_t begin = 0;
    for (std::size_t worker = 0; worker < workers; ++worker) {
        const auto end = begin + row_count / workers + (worker < row_count % workers);
        parts.emplace_back(begin, end, memory);
        begin = end;
    }

    auto team = run_openmp_chunks(workers, workers, [&](std::size_t job) noexcept {
        auto& part = parts[job];
        try {
            auto staged = stage_reverse_rows(transitions, state_map, terminal, index.remaining, part);
            if (!staged) {
                part.error.emplace(std::move(staged).error());
            }
        } catch (const WorklistDoesNotFit&) {
            part.budget_exceeded = true;
        } catch (...) {
            part.exception = std::current_exception();
        }
    });
    if (!team) {
        return Return::failure(std::move(team).error());
    }

    bool budget_exceeded = false;
    for (auto& part : parts) {
        if (part.error) {
            return Return::failure(std::move(*part.error));
        }
        if (part.exception) {
            std::rethrow_exception(part.exception);
        }
        budget_exceeded |= part.budget_exceeded;
    }
    if (budget_exceeded) {
        throw WorklistDoesNotFit{};
    }

    assemble_reverse_index(index, parts, static_cast<std::size_t>(commands));
    return Return::success(std::move(index));
}

} // namespace symbolic::detail
