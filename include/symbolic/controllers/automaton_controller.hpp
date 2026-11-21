#pragma once

#include <optional>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/controllers/policy.hpp>
#include <symbolic/discretization/command_set.hpp>
#include <symbolic/discretization/quantizer.hpp>
#include <symbolic/sets/state_set.hpp>
#include <symbolic/specifications/automaton.hpp>
#include <symbolic/specifications/labeling.hpp>
#include <symbolic/transitions/product_initialization.hpp>
#include <symbolic/transitions/product_state.hpp>

namespace symbolic {

/**
 * @brief Memory belonging to one automaton-controller execution.
 *
 * Before the first observation, automaton_state is empty.
 *
 * After a successful accepted observation, automaton_state contains
 * the DFA state after consuming that observation's label.
 *
 * completed is true after TargetReached.
 *
 * This object contains execution state, not scratch storage.
 */
struct AutomatonControllerMemory {
    std::optional<AutomatonStateId> automaton_state;
    bool completed = false;

    /**
     * @brief Begin a new execution.
     *
     * The next successful observation will consume its label starting
     * from the DFA's initial state.
     */
    void reset() noexcept {
        automaton_state.reset();
        completed = false;
    }
};

/**
 * @brief Consume one concrete observation and evaluate a product policy.
 *
 * On the first observation, initializes the product state using:
 *
 *     delta(initial_state, label(physical_state))
 *
 * On subsequent observations, advances the stored automaton state using:
 *
 *     delta(previous_memory, label(physical_state))
 *
 * If the new memory enters the rejecting sink, execution reports rejection.
 * Otherwise, the resulting product state is queried in the synthesized policy
 * and any selected command is decoded into command_output.
 *
 * @tparam BoundaryPolicy Boundary ownership policy used by the quantizer.
 * @tparam Labeler Certified physical-cell labeler.
 * @tparam Automaton Deterministic finite-task automaton.
 * @tparam Policy Policy indexed by encoded product states.
 *
 * @param observation New concrete observation.
 * @param quantizer Quantizer used for the physical state space.
 * @param labeler Labeler used to construct the product transitions.
 * @param automaton Task automaton used during synthesis.
 * @param encoding Product-state encoding used during synthesis.
 * @param physical_admissible Physical admissibility set used for synthesis.
 * @param policy Synthesized product-state reachability policy.
 * @param commands Command set used during synthesis.
 * @param memory Execution memory, committed only on successful progress.
 * @param quantization_workspace Scratch buffers for quantization.
 * @param labeling_workspace Workspace associated with labeler.
 * @param command_output Buffer receiving the concrete command.
 *
 * @return ApplyCommand, TargetReached, or OutsideWinningDomain on success;
 *         otherwise an Error.
 *
 * @pre All dependencies describe the same physical partition, boundary
 *      ownership, labels, automaton, product encoding, and command set
 *      used during synthesis.
 * @pre memory belongs to this execution and these dependencies.
 * @pre Each call represents one new observation in discrete time.
 * @pre All buffers satisfy their dependencies' lifetime and non-overlap
 *      requirements. command_output must not overlap those buffers.
 *
 * Equal dimensions and counts cannot establish semantic compatibility.
 *
 * @par Validation
 * Validate the following before modifying execution memory:
 * - Physical, automaton, product, alphabet, and command counts agree.
 * - labeler is compatible with physical_admissible.
 * - physical_admissible excludes outside_state.
 * - command_output has commands.dimension() elements.
 * - Any stored automaton state is valid.
 * - memory.completed is false.
 *
 * A call after completion returns invalid_argument; reset() is required
 * to begin a new execution.
 *
 * @par Admissibility
 * Quantize the observation first.
 *
 * If it maps to outside_state or is not in physical_admissible, return
 * OutsideWinningDomain with reason outside_physical_domain or inadmissible,
 * respectively, without consuming a label or modifying memory.
 *
 * Physical admissibility is checked before automaton acceptance.
 *
 * @par Labeling
 * Only a certified UniformCellLabel may be consumed.
 *
 * NonuniformCellLabel returns unsupported_configuration.
 * UnresolvedCellLabel returns numerical_failure.
 * Other dependency errors are propagated.
 *
 * No label is consumed for outside_state.
 *
 * @par Policy evaluation
 * A candidate memory equal to the rejecting sink returns
 * OutsideWinningDomain with reason automaton_rejected. Otherwise, query
 * the product policy. OutsideWinningDomain leaves memory unchanged.
 *
 * ApplyCommand decodes the selected command and then commits the new
 * automaton state.
 *
 * TargetReached commits the new automaton state and sets completed.
 * A terminal decision must correspond to an accepting automaton state.
 * An action at an accepting state or termination at a nonaccepting state
 * is an internal_invariant_violation.
 *
 * @par Transactional memory
 * On any failure, memory is unchanged.
 *
 * Candidate memory is held locally until labeling, policy lookup, and
 * any command decoding have succeeded.
 *
 * On TargetReached or OutsideWinningDomain, command_output is unchanged.
 * On failure, its contents are unspecified and must not be applied.
 *
 * @par Observation lifecycle
 * Repeating a successful call consumes another observation, even if its
 * numeric coordinates are identical.
 *
 * The function cannot detect duplicate delivery of the same time step.
 * The caller must ensure exactly one successful consumption per step.
 *
 * After OutsideWinningDomain, the synthesized guarantee no longer
 * applies. Unchanged memory does not certify that execution can resume.
 *
 * @par Execution
 * This function selects a command but does not apply it to the system.
 * Actuator delivery and observation scheduling belong to the application.
 *
 * @par Allocation
 * This adapter needs no additional dynamically allocated storage.
 * Allocation behavior otherwise depends on its dependencies.
 */
template<
    class BoundaryPolicy,
    CellLabeler Labeler,
    DeterministicTaskAutomaton Automaton,
    StateFeedbackPolicy Policy>
[[nodiscard]]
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
    VectorView command_output);

} // namespace symbolic

#include <symbolic/controllers/automaton_controller.tpp>
