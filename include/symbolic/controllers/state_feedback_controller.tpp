#pragma once

#include <utility>
#include <variant>

#include <symbolic/controllers/state_feedback_controller.hpp>

namespace symbolic::detail {

inline Result<void> decode_feedback_command(
    CommandId command, const CartesianCommandSet& commands, VectorView output, const char* operation)
{
    if (command.value == 0 || command.value > commands.command_count()) {
        return Result<void>::failure({
            ErrorCode::internal_invariant_violation, operation,
            "The policy returned an out-of-range command."
        });
    }
    return commands.command(command, output);
}

} // namespace symbolic::detail

namespace symbolic {

template<class BoundaryPolicy, StateFeedbackPolicy Policy>
Result<PolicyDecision> evaluate_state_feedback(
    ConstVectorView observation,
    const Quantizer<BoundaryPolicy>& quantizer,
    const Policy& policy,
    const CartesianCommandSet& commands,
    QuantizationWorkspace workspace,
    VectorView command_output)
{
    using Output = Result<PolicyDecision>;
    constexpr auto operation = "evaluate_state_feedback";
    if (command_output.size() != commands.dimension()) {
        return Output::failure({
            ErrorCode::dimension_mismatch, operation, "The command output has the wrong dimension."
        });
    }
    if (policy.ordinary_state_count() != quantizer.grid().cell_count() ||
        policy.command_count() != commands.command_count()) {
        return Output::failure({
            ErrorCode::incompatible_configuration, operation,
            "The policy, grid and command set counts must agree."
        });
    }

    auto physical = quantizer.quantize(observation, workspace);
    if (!physical) {
        auto error = std::move(physical).error();
        error.message += " [evaluate_state_feedback: quantizing observation]";
        return Output::failure(std::move(error));
    }
    if (physical.value() == outside_state) {
        return Output::success(OutsideWinningDomain{OutsideReason::outside_physical_domain});
    }

    auto decision = policy.query(physical.value());
    if (!decision) {
        auto error = std::move(decision).error();
        error.message += " [evaluate_state_feedback: querying the policy]";
        return Output::failure(std::move(error));
    }

    if (const auto* apply = std::get_if<ApplyCommand>(&decision.value())) {
        auto decoded = detail::decode_feedback_command(apply->command, commands, command_output, operation);
        if (!decoded) {
            auto error = std::move(decoded).error();
            error.message += " [evaluate_state_feedback: decoding the selected command]";
            return Output::failure(std::move(error));
        }
    }
    return decision;
}

} // namespace symbolic
