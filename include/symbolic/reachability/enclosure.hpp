/**
 * @file enclosure.hpp
 * @brief Interface for certified one-step reachable-set enclosures.
 */

#pragma once

#include <concepts>
#include <cstddef>

#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/discretization/box.hpp>

namespace symbolic {

/**
 * @brief Requirements for a certified box-enclosure provider.
 *
 * A provider binds a concrete dynamics model to an enclosure method
 * and its required user-supplied assumptions.
 *
 * For an input state box B, concrete command u, and disturbance
 * box W, successful evaluation produces an output box Y satisfying:
 *
 *     f(B, u, W) is a subset of Y.
 *
 * This includes numerical evaluation and rounding errors.
 *
 * The state box may conservatively enclose a closed grid cell.
 * Enclosing its entire image then also encloses the cell's image.
 *
 * Required members:
 * - Workspace: method-specific reusable temporary storage.
 * - state_dimension(): number of state coordinates.
 * - command_dimension(): number of command coordinates.
 * - disturbance_dimension(): number of disturbance coordinates.
 * - make_workspace(): creates compatible temporary storage.
 * - enclose(): computes a certified output box.
 *
 * Configuration contract:
 * - Dimensions remain constant during use.
 * - The provider's model and assumptions remain valid during use.
 * - User-declared mathematical properties are trusted.
 * - Construction validates configuration structure and numerical
 *   data, but need not prove monotonicity or derivative bounds.
 * - Assumptions must cover every state, command, and disturbance
 *   supplied to enclose().
 *
 * Workspace contract:
 * - make_workspace() may allocate.
 * - Its result is compatible with the provider that created it.
 * - Compatibility with other provider instances is not assumed.
 * - Each concurrent call uses an independent workspace.
 * - Workspace contents may change on success or failure.
 *
 * Evaluation contract:
 * - State and output bounds each have state_dimension() elements.
 * - command has command_dimension() elements.
 * - Disturbance bounds each have disturbance_dimension() elements.
 * - Input bounds and command values are finite.
 * - Every input lower bound is <= its corresponding upper bound.
 * - Output buffers do not overlap each other, the inputs, or
 *   workspace storage.
 * - Inputs lie within the model and method's supported domain.
 *
 * A disturbance dimension of zero uses two empty bound spans
 * and represents the unique disturbance in zero dimensions.
 *
 * On success:
 * - Both output vectors are fully written.
 * - Output bounds are finite and componentwise ordered.
 * - The output encloses every possible next state for the supplied
 *   boxes and fixed command.
 * - No allocation occurs.
 *
 * On failure:
 * - Output contents are unspecified and must not be consumed.
 * - The provider returns an Error rather than uncertified bounds.
 *
 * Expected error categories:
 * - ErrorCode::dimension_mismatch for incorrect buffer dimensions.
 * - ErrorCode::invalid_argument for nonfinite input values.
 * - ErrorCode::invalid_bounds for reversed input bounds.
 * - ErrorCode::incompatible_configuration for a detected workspace
 *   or configuration mismatch.
 * - ErrorCode::unsupported_configuration for an unsupported request.
 * - ErrorCode::numerical_failure when a finite conservative enclosure
 *   cannot be certified.
 *
 * Output coordinates are expressed before periodic normalization.
 * The result must not be clipped to the grid domain: possible exits
 * must remain visible to symbolic successor construction.
 *
 * @note This concept checks signatures, not mathematical soundness.
 * @note A box enclosure need not equal the exact reachable set or
 *       be the tightest possible enclosing box.
 * @note Ordinary floating-point model evaluation alone does not
 *       establish the required inclusion.
 * @note Concurrent calls require a provider safe for concurrent
 *       const operations and independent output/workspace storage.
 * @note Input and output views are not retained after the call.
 * @note Error construction may allocate and throw.
 */
template<class Provider>
concept BoxEnclosureProvider =
    requires(
        const Provider& provider,
        typename Provider::Workspace& workspace,
        BoxView state_box,
        ConstVectorView command,
        BoxView disturbance_box,
        MutableBoxView output)
{
    typename Provider::Workspace;

    { provider.state_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { provider.command_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { provider.disturbance_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { provider.make_workspace() }
        -> std::same_as<Result<typename Provider::Workspace>>;

    { provider.enclose(
        state_box,
        command,
        disturbance_box,
        output,
        workspace) }
        -> std::same_as<Result<void>>;
};

} 