#pragma once

#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/controllers/policy.hpp>
#include <symbolic/discretization/command_set.hpp>
#include <symbolic/discretization/quantizer.hpp>

namespace symbolic {

/**
 * @brief Evaluate a symbolic policy at a concrete observation.
 *
 * Performs the following operations:
 * 1. Quantize the observation.
 * 2. Query the policy using the resulting StateId.
 * 3. Decode the selected command when the decision is ApplyCommand.
 *
 * This function supports both safety and reachability policies.
 * It does not synthesize a policy or advance the physical system.
 *
 * @tparam BoundaryPolicy Boundary ownership policy used by the quantizer.
 * @tparam Policy Symbolic state-feedback policy.
 *
 * @param observation Concrete state to quantize.
 * @param quantizer Quantizer associated with the policy's physical grid.
 * @param policy Synthesized physical-state policy.
 * @param commands Command set used during synthesis.
 * @param workspace Scratch buffers required by the quantizer.
 * @param command_output Buffer receiving the decoded concrete command.
 *
 * @return ApplyCommand, TargetReached, or OutsideWinningDomain on success;
 *         otherwise an Error.
 *
 * @pre The quantizer uses exactly the grid, state encoding, and boundary
 *      ownership convention used to construct the policy.
 * @pre The command set uses exactly the command encoding used in synthesis.
 * @pre The policy is indexed by physical states, not product states.
 * @pre Input, output, and workspace buffers satisfy the quantizer's
 *      non-overlap requirements. command_output must not overlap them.
 *
 * Matching counts alone cannot establish these semantic requirements.
 *
 * @par Validation
 * Before evaluation, validate that:
 * - command_output.size() equals commands.dimension();
 * - policy.command_count() equals commands.command_count();
 * - policy.ordinary_state_count() equals quantizer.grid().cell_count().
 *
 * Count mismatches return incompatible_configuration. Buffer-size
 * mismatches return dimension_mismatch. Matching counts do not replace
 * the semantic preconditions above.
 *
 * Observation and workspace validation is delegated to the quantizer.
 * A command returned by the policy must be within the command set.
 * An invalid command returned by a successful policy query is an
 * internal_invariant_violation.
 *
 * @par Outside observations
 * A successfully quantized outside_state returns OutsideWinningDomain with
 * reason outside_physical_domain before consulting the policy.
 *
 * @par Output validity
 * command_output contains a valid command only when this function
 * succeeds with ApplyCommand.
 *
 * For TargetReached or OutsideWinningDomain, command_output is unchanged.
 * On failure, its contents are unspecified and must not be applied.
 *
 * @par Execution
 * ApplyCommand means a command was selected and decoded; this function
 * does not send it to an actuator.
 *
 * TargetReached terminates a reachability task. It does not establish
 * that the system can remain inside the target.
 *
 * @par Allocation
 * This adapter needs no additional dynamically allocated storage.
 * Allocation behavior otherwise depends on its dependencies.
 */
template<class BoundaryPolicy, StateFeedbackPolicy Policy>
[[nodiscard]]
Result<PolicyDecision> evaluate_state_feedback(
    ConstVectorView observation,
    const Quantizer<BoundaryPolicy>& quantizer,
    const Policy& policy,
    const CartesianCommandSet& commands,
    QuantizationWorkspace workspace,
    VectorView command_output);

} // namespace symbolic

#include <symbolic/controllers/state_feedback_controller.tpp>
