#include <symbolic/specifications/automaton.hpp>

#include <algorithm>
#include <cstddef>
#include <limits>
#include <new>
#include <stdexcept>
#include <utility>

namespace symbolic {

DenseDfa::DenseDfa(
    std::uint64_t state_count,
    std::uint64_t alphabet_size,
    AutomatonStateId initial_state,
    std::optional<AutomatonStateId> rejecting_sink,
    std::vector<AutomatonStateId> transitions,
    std::vector<std::uint8_t> accepting) noexcept
    : state_count_(state_count),
      alphabet_size_(alphabet_size),
      initial_state_(initial_state),
      rejecting_sink_(rejecting_sink),
      transitions_(std::move(transitions)),
      accepting_(std::move(accepting)) {}

Result<DenseDfa> DenseDfa::create(
    std::uint64_t state_count,
    std::uint64_t alphabet_size,
    AutomatonStateId initial_state,
    std::span<const AutomatonStateId> transitions,
    std::span<const AutomatonStateId> accepting_states,
    std::optional<AutomatonStateId> rejecting_sink)
{
    using Output = Result<DenseDfa>;
    constexpr auto operation = "DenseDfa::create";
    constexpr auto max_count = std::uint64_t{1} << 32;

    if (state_count == 0 || state_count > max_count ||
        alphabet_size == 0 || alphabet_size > max_count) {
        return Output::failure({
            ErrorCode::invalid_argument, operation,
            "State count and alphabet size must each be in [1, 2^32]."
        });
    }
    if (state_count > std::numeric_limits<std::uint64_t>::max() / alphabet_size ||
        state_count * alphabet_size > std::numeric_limits<std::size_t>::max()) {
        return Output::failure({
            ErrorCode::arithmetic_overflow, operation,
            "The transition table size is not representable."
        });
    }
    if (transitions.size() != state_count * alphabet_size) {
        return Output::failure({
            ErrorCode::dimension_mismatch, operation,
            "Provide one successor for every automaton state and label."
        });
    }

    const auto valid_state = [state_count](AutomatonStateId state) {
        return state.value < state_count;
    };
    if (!valid_state(initial_state) ||
        (rejecting_sink && !valid_state(*rejecting_sink)) ||
        !std::ranges::all_of(transitions, valid_state) ||
        !std::ranges::all_of(accepting_states, valid_state)) {
        return Output::failure({
            ErrorCode::invalid_identifier, operation,
            "The automaton configuration contains an out-of-range state."
        });
    }

    try {
        std::vector<std::uint8_t> accepting(static_cast<std::size_t>(state_count), 0);
        for (const auto state : accepting_states) {
            if (accepting[state.value] != 0) {
                return Output::failure({
                    ErrorCode::invalid_argument, operation,
                    "An accepting state was supplied more than once."
                });
            }
            accepting[state.value] = 1;
        }

        if (rejecting_sink) {
            const auto first = static_cast<std::size_t>(rejecting_sink->value * alphabet_size);
            const auto row = transitions.subspan(first, static_cast<std::size_t>(alphabet_size));
            if (accepting[rejecting_sink->value] != 0 ||
                !std::ranges::all_of(row, [rejecting_sink](AutomatonStateId successor) {
                    return successor == *rejecting_sink;
                })) {
                return Output::failure({
                    ErrorCode::invalid_argument, operation,
                    "The rejecting sink must be nonaccepting and absorbing."
                });
            }
        }

        return Output::success(DenseDfa{
            state_count, alphabet_size, initial_state, rejecting_sink,
            {transitions.begin(), transitions.end()}, std::move(accepting)
        });
    } catch (const std::bad_alloc&) {
        return Output::failure({
            ErrorCode::resource_exhausted, operation, "Unable to allocate DFA storage."
        });
    } catch (const std::length_error&) {
        return Output::failure({
            ErrorCode::resource_exhausted, operation, "DFA storage exceeds container capacity."
        });
    }
}

Result<bool> DenseDfa::is_accepting(AutomatonStateId state) const
{
    if (state.value >= state_count_) {
        return Result<bool>::failure({
            ErrorCode::invalid_identifier, "DenseDfa::is_accepting",
            "The automaton state is out of range."
        });
    }
    return Result<bool>::success(accepting_[state.value] != 0);
}

Result<AutomatonStateId> DenseDfa::next(AutomatonStateId state, LabelId label) const
{
    if (state.value >= state_count_ || label.value >= alphabet_size_) {
        return Result<AutomatonStateId>::failure({
            ErrorCode::invalid_identifier, "DenseDfa::next",
            "The automaton state or label is out of range."
        });
    }

    const auto index = static_cast<std::size_t>(state.value * alphabet_size_ + label.value);
    return Result<AutomatonStateId>::success(transitions_[index]);
}

} // namespace symbolic
