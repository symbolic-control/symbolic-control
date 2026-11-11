/**
 * @file certified_dynamics.hpp
 * @brief Interface for certified evaluation of concrete dynamics.
 */

#pragma once

#include <concepts>
#include <cstddef>

#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/discretization/box.hpp>

namespace symbolic {

/**
 * @brief Requirements for certified point evaluation of dynamics.
 *
 * For fixed concrete inputs x, u, and w, successful evaluation
 * returns a finite closed box containing the mathematical value
 * f(x, u, w).
 *
 * Input Real values denote their exact represented values.
 * The model must document the mathematical interpretation of
 * stored parameters and any bounds used to represent them.
 *
 * The enclosure must account for all numerical errors involved
 * in evaluation, including arithmetic, elementary functions,
 * and parameter representation where applicable.
 *
 * Required members:
 * - Workspace: reusable method-specific temporary storage.
 * - state_dimension(): number of state coordinates.
 * - command_dimension(): number of command coordinates.
 * - disturbance_dimension(): number of disturbance coordinates.
 * - make_workspace(): creates compatible temporary storage.
 * - evaluate_enclosed(): computes certified point-value bounds.
 *
 * Configuration contract:
 * - Dimensions remain constant throughout use.
 * - The evaluator documents its supported evaluation domain.
 * - Model parameters and numerical configuration remain valid
 *   throughout use.
 * - If an ordinary evaluator is supplied alongside this evaluator,
 *   both describe the same mathematical dynamics.
 *
 * Workspace contract:
 * - make_workspace() may allocate.
 * - Workspace is compatible with the evaluator that created it.
 * - Compatibility with other instances is not assumed.
 * - Concurrent calls use independent workspaces.
 * - Workspace contents are unspecified after failure.
 *
 * Evaluation contract:
 * - state has state_dimension() elements.
 * - command has command_dimension() elements.
 * - disturbance has disturbance_dimension() elements.
 * - Both output vectors have state_dimension() elements.
 * - Every input component is finite.
 * - Inputs belong to the supported evaluation domain.
 * - Output buffers do not overlap each other, the inputs,
 *   or workspace storage.
 *
 * A zero disturbance dimension is represented by an empty span.
 *
 * On success:
 * - Both output vectors are fully written.
 * - Bounds are finite and componentwise ordered.
 * - output.lower <= f(state, command, disturbance) <= output.upper.
 * - No allocation occurs.
 *
 * On failure, output contents are unspecified and must not be used.
 *
 * Expected error categories:
 * - ErrorCode::dimension_mismatch for incorrect buffer dimensions.
 * - ErrorCode::invalid_argument for nonfinite inputs or detected
 *   violations of the evaluation domain.
 * - ErrorCode::incompatible_configuration for a detected workspace
 *   or numerical-configuration mismatch.
 * - ErrorCode::numerical_failure when certification fails or no
 *   finite enclosure can be produced.
 *
 * Results must not be clipped to the abstraction domain.
 * Periodic normalization is performed separately.
 *
 * @note This concept checks signatures only. Certification is a
 *       semantic obligation of the implementation.
 * @note Increasing precision alone does not establish certification.
 * @note Widening an ordinary result by an arbitrary epsilon or one
 *       adjacent floating-point value is not generally sufficient.
 * @note Implementations must document their supported compiler and
 *       floating-point environment assumptions.
 * @note Concurrent calls require an evaluator safe for concurrent
 *       const calls and independent output/workspace storage.
 * @note Views supplied to evaluation are not retained.
 * @note Error construction may allocate and throw.
 */
template<class Evaluator>
concept CertifiedDynamicsEvaluator =
    requires(
        const Evaluator& evaluator,
        typename Evaluator::Workspace& workspace,
        ConstVectorView state,
        ConstVectorView command,
        ConstVectorView disturbance,
        MutableBoxView output)
{
    typename Evaluator::Workspace;

    { evaluator.state_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { evaluator.command_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { evaluator.disturbance_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { evaluator.make_workspace() }
        -> std::same_as<Result<typename Evaluator::Workspace>>;

    { evaluator.evaluate_enclosed(
        state,
        command,
        disturbance,
        output,
        workspace) }
        -> std::same_as<Result<void>>;
};

} 