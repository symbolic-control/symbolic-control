#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <variant>

#include <symbolic/transitions/product_initialization.hpp>

namespace symbolic::detail {

inline bool matching_label_alphabets(std::uint64_t alphabet_size, std::uint64_t automaton_size) noexcept
{
    return alphabet_size != 0 && alphabet_size <= (std::uint64_t{1} << 32) &&
        alphabet_size == automaton_size;
}

template<CellLabeler Labeler, DeterministicTaskAutomaton Automaton>
bool matching_product_labeling(
    const ProductStateSpace& encoding, const Labeler& labeler, const Automaton& automaton) noexcept
{
    return labeler.ordinary_state_count() == encoding.physical_state_count() &&
        automaton.state_count() == encoding.automaton_state_count() &&
        matching_label_alphabets(labeler.alphabet_size(), automaton.alphabet_size());
}

inline Error with_physical_state_context(Error error, const char* operation, StateId state)
{
    error.message += " [";
    error.message += operation;
    error.message += ": physical state " + std::to_string(state.value) + "]";
    return error;
}

// Consumes the label of an ordinary physical cell from the supplied memory.
template<CellLabeler Labeler, DeterministicTaskAutomaton Automaton>
Result<AutomatonStateId> consume_cell_label(
    StateId physical,
    AutomatonStateId memory,
    const Labeler& labeler,
    const Automaton& automaton,
    typename Labeler::Workspace& workspace,
    const char* operation)
{
    using Output = Result<AutomatonStateId>;
    const auto failure = [operation, physical](Error error) {
        return Output::failure(with_physical_state_context(std::move(error), operation, physical));
    };
    if (memory.value >= automaton.state_count()) {
        return failure({
            ErrorCode::internal_invariant_violation, operation, "Invalid source automaton state."
        });
    }

    auto classified = labeler.classify(physical, workspace);
    if (!classified) {
        return failure(std::move(classified).error());
    }
    const auto* uniform = std::get_if<UniformCellLabel>(&classified.value());
    if (!uniform) {
        if (std::holds_alternative<NonuniformCellLabel>(classified.value())) {
            return failure({
                ErrorCode::unsupported_configuration, operation, "The cell has a nonuniform label."
            });
        }
        return failure({
            ErrorCode::numerical_failure, operation, "The cell's label is unresolved."
        });
    }
    if (uniform->label.value >= labeler.alphabet_size()) {
        return failure({
            ErrorCode::internal_invariant_violation, operation, "The labeler returned an invalid label."
        });
    }

    auto next = automaton.next(memory, uniform->label);
    if (!next) {
        return failure(std::move(next).error());
    }
    if (next.value().value >= automaton.state_count()) {
        return failure({
            ErrorCode::internal_invariant_violation, operation,
            "The automaton returned an invalid successor state."
        });
    }
    return next;
}

} // namespace symbolic::detail

namespace symbolic {

template<CellLabeler Labeler, DeterministicTaskAutomaton Automaton>
Result<StateId> initialize_product_state(
    StateId physical_state,
    const ProductStateSpace& encoding,
    const Labeler& labeler,
    const Automaton& automaton,
    typename Labeler::Workspace& workspace)
{
    constexpr auto operation = "initialize_product_state";
    if (physical_state.value > encoding.physical_state_count()) {
        return Result<StateId>::failure({
            ErrorCode::invalid_identifier, operation, "The initial physical state is out of range."
        });
    }
    if (!detail::matching_product_labeling(encoding, labeler, automaton)) {
        return Result<StateId>::failure({
            ErrorCode::incompatible_configuration, operation,
            "The labeler and automaton counts must match the product configuration."
        });
    }
    if (physical_state == outside_state) {
        return Result<StateId>::success(outside_state);
    }

    auto memory = detail::consume_cell_label(
        physical_state, automaton.initial_state(), labeler, automaton, workspace, operation);
    if (!memory) {
        return Result<StateId>::failure(std::move(memory).error());
    }
    return encoding.encode({physical_state, memory.value()});
}

} // namespace symbolic
