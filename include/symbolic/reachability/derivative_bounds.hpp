/**
 * @file derivative_bounds.hpp
 * @brief Interfaces for absolute Jacobian bounds.
 */

#pragma once

#include <concepts>
#include <cstddef>

#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/discretization/box.hpp>

namespace symbolic {

/**
 * @brief Read-only views of absolute Jacobian bounds.
 *
 * Both matrices use contiguous row-major storage.
 *
 * For state dimension nx and disturbance dimension nw:
 * - state has nx * nx elements.
 * - disturbance has nx * nw elements.
 *
 * Entries are addressed as:
 *
 * @code
 * state[i * nx + j]        // Bounds |df_i / dx_j|.
 * disturbance[i * nw + k]  // Bounds |df_i / dw_k|.
 * @endcode
 *
 * Every entry must be finite and nonnegative.
 *
 * @note Does not own storage or perform validation.
 * @note Referenced storage must remain valid throughout use.
 * @note Dimensions are supplied by the associated provider.
 */
struct DerivativeBoundsView {
    /** @brief Row-major absolute state-Jacobian bounds. */
    ConstVectorView state;

    /** @brief Row-major absolute disturbance-Jacobian bounds. */
    ConstVectorView disturbance;
};

/**
 * @brief Writable buffers for absolute Jacobian bounds.
 *
 * Buffer sizes and matrix layout follow DerivativeBoundsView.
 * The buffers must not overlap.
 *
 * @note Output entries need satisfy the bound contract only after
 *       the producing operation succeeds.
 */
struct MutableDerivativeBoundsView {
    /** @brief Destination for absolute state-Jacobian bounds. */
    VectorView state;

    /** @brief Destination for absolute disturbance-Jacobian bounds. */
    VectorView disturbance;

    /**
     * @brief Returns read-only views of the same storage.
     *
     * @note Does not copy elements, validate bounds, or extend
     *       the lifetime of the underlying storage.
     */
    [[nodiscard]]
    constexpr DerivativeBoundsView as_const() const noexcept {
        return {state, disturbance};
    }
};

/**
 * @brief Requirements for a provider of absolute Jacobian bounds.
 *
 * For a supplied state box B, disturbance box W, and fixed command u,
 * successful evaluation returns matrices Dx and Dw satisfying:
 *
 *     |df_i/dx_j(x, u, w)| <= Dx[i, j]
 *     |df_i/dw_k(x, u, w)| <= Dw[i, k]
 *
 * for every x in B and w in W.
 *
 * The model must be continuously differentiable with respect to
 * state and disturbance on an open neighborhood of B x W for
 * the supplied command.
 *
 * Bounds apply throughout the entire boxes, including boundaries.
 * Values sampled at selected points are not sufficient unless
 * accompanied by a valid argument bounding the remaining domain.
 *
 * No derivative bounds with respect to the command are required:
 * the command remains fixed during one enclosure computation.
 *
 * Required members:
 * - Workspace: reusable temporary storage.
 * - state_dimension(): number of state coordinates.
 * - command_dimension(): number of command coordinates.
 * - disturbance_dimension(): number of disturbance coordinates.
 * - make_workspace(): creates compatible temporary storage.
 * - bound(): writes the absolute Jacobian bounds.
 *
 * Configuration contract:
 * - Dimensions remain constant during use.
 * - State dimension is positive.
 * - The provider describes the same mathematical dynamics as the
 *   certified evaluator used by the reachability method.
 * - The supported domain and assumptions are documented.
 * - Mathematical validity of user-supplied bounds is trusted.
 *
 * A constant provider may return the same matrices for every
 * supported request. A local provider may use the boxes and command
 * to return tighter bounds.
 *
 * Workspace contract:
 * - Workspace is move constructible.
 * - make_workspace() may allocate.
 * - Workspace is compatible with the provider that created it.
 * - Compatibility with other instances is not assumed.
 * - Concurrent calls require independent workspaces.
 *
 * Evaluation contract:
 * - Each state-box vector has state_dimension() elements.
 * - command has command_dimension() elements.
 * - Each disturbance-box vector has disturbance_dimension() elements.
 * - output.state has state_dimension() * state_dimension() elements.
 * - output.disturbance has state_dimension() *
 *   disturbance_dimension() elements.
 * - Size products are checked for overflow before use.
 * - Inputs are finite, with componentwise ordered box bounds.
 * - Inputs lie within the supported domain.
 * - Output buffers do not overlap each other, inputs, or workspace.
 *
 * A disturbance dimension of zero uses empty disturbance-box
 * vectors and an empty output.disturbance buffer.
 *
 * On success:
 * - Every output entry has been written.
 * - Every output entry is finite and nonnegative.
 * - The matrices satisfy the declared derivative inequalities.
 * - No allocation occurs.
 *
 * Computed bounds must account for numerical errors so that the
 * stored values remain upper bounds. Ordinary rounded estimates
 * are not sufficient without a justified error allowance.
 *
 * Expected error categories:
 * - ErrorCode::dimension_mismatch for incorrect buffer sizes.
 * - ErrorCode::invalid_argument for nonfinite input values.
 * - ErrorCode::invalid_bounds for reversed box bounds.
 * - ErrorCode::arithmetic_overflow for unrepresentable size products.
 * - ErrorCode::incompatible_configuration for detected workspace
 *   or configuration mismatches.
 * - ErrorCode::unsupported_configuration for unsupported requests.
 * - ErrorCode::numerical_failure if finite nonnegative upper bounds
 *   cannot be produced reliably.
 *
 * @note This concept checks signatures and workspace construction
 *       properties, not mathematical validity.
 * @note On failure, output and workspace contents are unspecified.
 * @note Views passed to bound() are not retained.
 * @note Concurrent calls require a provider safe for concurrent
 *       const calls and independent output/workspace storage.
 * @note Error construction may allocate and throw.
 */
template<class Provider>
concept DerivativeBoundsProvider =
    requires {
        typename Provider::Workspace;
        requires std::move_constructible<typename Provider::Workspace>;
    }
    && requires(
        const Provider& provider,
        typename Provider::Workspace& workspace,
        BoxView state_box,
        ConstVectorView command,
        BoxView disturbance_box,
        MutableDerivativeBoundsView output)
{
    { provider.state_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { provider.command_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { provider.disturbance_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { provider.make_workspace() }
        -> std::same_as<Result<typename Provider::Workspace>>;

    { provider.bound(
        state_box,
        command,
        disturbance_box,
        output,
        workspace) }
        -> std::same_as<Result<void>>;
};

} 