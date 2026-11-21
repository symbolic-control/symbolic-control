#pragma once

#include <concepts>
#include <utility>
#include <variant>

#include <symbolic/controllers/automaton_controller.hpp>
#include <symbolic/controllers/state_feedback_controller.hpp>

namespace symbolic {

template<
    class BoundaryPolicy,
    CellLabeler Labeler,
    DeterministicTaskAutomaton Automaton,
    StateFeedbackPolicy Policy>
Result<PolicyDecision> evaluate_automaton_feedback(
    ConstVectorView observation,
    const Quantizer<BoundaryPolicy>& quantizer,
    const Labeler& labeler,
    const Automaton& automaton,
    const ProductStateSpace& encoding,
    const typename Labeler::Set& physical_admissible,
    const Policy& policy,
    const CartesianCommandSet& commands,
    AutomatonControllerMemory& memory,
    QuantizationWorkspace quantization_workspace,
    typename Labeler::Workspace& labeling_workspace,
    VectorView command_output)
{
    using Output = Result<PolicyDecision>;
    constexpr auto operation = "evaluate_automaton_feedback";
    if (command_output.size() != commands.dimension()) {
        return Output::failure({
            ErrorCode::dimension_mismatch, operation, "The command output has the wrong dimension."
        });
    }
    if (!detail::matching_product_labeling(encoding, labeler, automaton) ||
        quantizer.grid().cell_count() != encoding.physical_state_count() ||
        physical_admissible.ordinary_state_count() != encoding.physical_state_count() ||
        policy.ordinary_state_count() != encoding.ordinary_state_count() ||
        policy.command_count() != commands.command_count() ||
        !labeler.compatible_with(physical_admissible)) {
        return Output::failure({
            ErrorCode::incompatible_configuration, operation,
            "The grid, domains, policy, commands, automaton and labeler must match the product configuration."
        });
    }
    if constexpr (std::same_as<typename Labeler::Set, typename Policy::Set>) {
        if (physical_admissible.compatible_with(policy.winning_domain())) {
            return Output::failure({
                ErrorCode::incompatible_configuration, operation,
                "The physical domain and product policy must use distinct universes."
            });
        }
    }
    if (memory.completed) {
        return Output::failure({
            ErrorCode::invalid_argument, operation, "Reset the completed controller before evaluating an observation."
        });
    }
    if (memory.automaton_state && memory.automaton_state->value >= encoding.automaton_state_count()) {
        return Output::failure({
            ErrorCode::invalid_identifier, operation, "Stored automaton memory is out of range."
        });
    }

    auto includes_outside = physical_admissible.contains(outside_state);
    if (!includes_outside) {
        return Output::failure(std::move(includes_outside).error());
    }
    if (includes_outside.value()) {
        return Output::failure({
            ErrorCode::invalid_argument, operation, "Physical admissibility includes state zero."
        });
    }

    auto observed = quantizer.quantize(observation, quantization_workspace);
    if (!observed) {
        auto error = std::move(observed).error();
        error.message += " [evaluate_automaton_feedback: quantizing observation]";
        return Output::failure(std::move(error));
    }
    const auto physical = observed.value();
    if (physical == outside_state) {
        return Output::success(OutsideWinningDomain{OutsideReason::outside_physical_domain});
    }

    auto admissible = physical_admissible.contains(physical);
    if (!admissible) {
        return Output::failure(detail::with_physical_state_context(
            std::move(admissible).error(), operation, physical));
    }
    if (!admissible.value()) {
        return Output::success(OutsideWinningDomain{OutsideReason::inadmissible});
    }

    const auto previous = memory.automaton_state.value_or(automaton.initial_state());
    auto updated = detail::consume_cell_label(
        physical, previous, labeler, automaton, labeling_workspace, operation);
    if (!updated) {
        return Output::failure(std::move(updated).error());
    }
    const auto candidate = updated.value();
    if (automaton.rejecting_sink() == candidate) {
        return Output::success(OutsideWinningDomain{OutsideReason::automaton_rejected});
    }

    auto product = encoding.encode({physical, candidate});
    if (!product) {
        return Output::failure(std::move(product).error());
    }
    const auto failure = [physical](Error error) {
        return Output::failure(detail::with_physical_state_context(
            std::move(error), "evaluate_automaton_feedback", physical));
    };
    auto decision = policy.query(product.value());
    if (!decision) {
        return failure(std::move(decision).error());
    }
    if (std::holds_alternative<OutsideWinningDomain>(decision.value())) {
        return decision;
    }

    auto accepting = automaton.is_accepting(candidate);
    if (!accepting) {
        return failure(std::move(accepting).error());
    }
    const bool terminal = std::holds_alternative<TargetReached>(decision.value());
    if (terminal != accepting.value()) {
        return failure({
            ErrorCode::internal_invariant_violation, operation,
            "The policy's terminal decision disagrees with automaton acceptance."
        });
    }

    if (const auto* apply = std::get_if<ApplyCommand>(&decision.value())) {
        auto decoded = detail::decode_feedback_command(apply->command, commands, command_output, operation);
        if (!decoded) {
            return failure(std::move(decoded).error());
        }
    }

    memory.automaton_state = candidate;
    memory.completed = terminal;
    return decision;
}

} // namespace symbolic
