#pragma once

#include <algorithm>
#include <string>
#include <utility>

#include <symbolic/transitions/reverse_transition_index.hpp>

namespace symbolic::detail {

template<SuccessorProvider Transitions>
Result<ReverseTransitionIndex> make_reverse_transition_index(
    const Transitions& transitions,
    const WorklistStateMap& state_map,
    std::span<const PackedStateSet::Word> terminal,
    WorklistMemory& memory)
{
    using Index = ReverseTransitionIndex;
    using Id = Index::Id;
    using Return = Result<Index>;

    Index index(memory);
    const auto states = transitions.ordinary_state_count();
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

    auto workspace_result = transitions.make_workspace();
    if (!workspace_result) {
        auto error = std::move(workspace_result).error();
        error.message += " [make_reverse_transition_index: creating workspace]";
        return Return::failure(std::move(error));
    }
    auto workspace = std::move(workspace_result).value();
    std::pmr::vector<Id> staged(&memory);

    for (std::size_t source = 1; source <= row_count; ++source) {
        const auto state = state_map.state_at(source).value;
        if (!state_map.row_is_admissible(source)
            || (!terminal.empty() && contains_packed_state(terminal, state))) {
            continue;
        }

        const auto pair_start = (source - 1) * static_cast<std::size_t>(commands);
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
            index.remaining[pair] = static_cast<Id>(staged.size() - begin);
            for (auto i = begin; i < staged.size(); ++i) {
                ++index.offsets[staged[i]];
            }
        }
    }

    for (std::size_t i = 1; i < index.offsets.size(); ++i) {
        index.offsets[i] += index.offsets[i - 1];
    }
    index.pairs.resize(staged.size());
    if (!staged.empty()) {
        // The offsets are write cursors during scatter. Each one finishes at
        // the original start of the next row, so a right shift restores them.
        std::size_t edge = 0;
        for (std::size_t pair = 0; pair < index.remaining.size(); ++pair) {
            const auto end = edge + index.remaining[pair];
            for (; edge < end; ++edge) {
                const auto successor = staged[edge];
                index.pairs[index.offsets[successor - 1]++] = static_cast<Id>(pair);
            }
        }
        std::move_backward(index.offsets.begin(), index.offsets.end() - 1, index.offsets.end());
        index.offsets.front() = 0;
    }
    return Return::success(std::move(index));
}

} // namespace symbolic::detail
