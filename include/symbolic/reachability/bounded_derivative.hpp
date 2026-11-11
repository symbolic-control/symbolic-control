/**
 * @file bounded_derivative.hpp
 * @brief Reachable-set enclosures using absolute Jacobian bounds.
 */

#pragma once

#include <concepts>
#include <cstddef>
#include <vector>

#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/discretization/box.hpp>
#include <symbolic/models/certified_dynamics.hpp>
#include <symbolic/reachability/derivative_bounds.hpp>

namespace symbolic {

/**
 * @brief Certified enclosure using point evaluation and derivative bounds.
 *
 * @tparam Evaluator Certified evaluator of the concrete dynamics.
 * @tparam BoundsProvider Provider of absolute Jacobian bounds.
 *
 * Given state box B, disturbance box W, and fixed command u:
 *
 * 1. Select representable centers cx in B and cw in W.
 * 2. Compute conservative componentwise radii rx and rw.
 * 3. Obtain absolute Jacobian bounds Dx and Dw on B x W.
 * 4. Compute a certified enclosure [yl, yu] of f(cx, u, cw).
 * 5. Compute an upper bound r >= Dx * rx + Dw * rw.
 * 6. Return outward bounds enclosing [yl - r, yu + r].
 *
 * Radius construction must account for center rounding:
 *
 *     rx[i] >= max(cx[i] - B.lower[i],
 *                  B.upper[i] - cx[i]).
 *
 * The analogous condition applies to rw.
 *
 * Every arithmetic stage must preserve conservative bounds.
 *
 * @note Borrows both dependencies. They must outlive this provider
 *       and its workspaces and must not be moved or reconfigured
 *       while borrowed.
 * @note Both dependencies must describe the same mathematical model
 *       and parameter configuration. Matching dimensions alone
 *       cannot establish this.
 * @note Derivative-bound validity and differentiability assumptions
 *       are supplied by the user and are not numerically proved.
 * @note Output is not clipped or periodically normalized.
 */
template<
    CertifiedDynamicsEvaluator Evaluator,
    DerivativeBoundsProvider BoundsProvider>
    requires std::move_constructible<typename Evaluator::Workspace>
class BoundedDerivativeEnclosure {
public:
    /**
     * @brief Reusable storage for one enclosure computation.
     *
     * Holds dependency workspaces, dense derivative matrices,
     * centers, radii, and certified point-evaluation buffers.
     *
     * Compatible with providers borrowing the same unchanged
     * evaluator and derivative-bounds provider instances.
     *
     * @note Each concurrent call requires a separate workspace.
     */
    class Workspace {
    public:
        Workspace(const Workspace&) = delete;
        Workspace& operator=(const Workspace&) = delete;

        Workspace(Workspace&&) = default;
        Workspace& operator=(Workspace&&) = delete;

    private:
        friend class BoundedDerivativeEnclosure;

        /**
         * @brief Constructs workspace from validated dependencies.
         *
         * Buffer allocation is performed by make_workspace().
         */
        Workspace(
            const Evaluator* evaluator,
            const BoundsProvider* bounds_provider,
            typename Evaluator::Workspace evaluator_workspace,
            typename BoundsProvider::Workspace bounds_workspace);

        const Evaluator* evaluator_;
        const BoundsProvider* bounds_provider_;

        typename Evaluator::Workspace evaluator_workspace_;
        typename BoundsProvider::Workspace bounds_workspace_;

        std::vector<Real> state_center_;
        std::vector<Real> disturbance_center_;

        std::vector<Real> state_radius_;
        std::vector<Real> disturbance_radius_;

        // Dense row-major matrices.
        std::vector<Real> state_derivative_bounds_;
        std::vector<Real> disturbance_derivative_bounds_;

        // Certified enclosure of the center evaluation.
        std::vector<Real> center_lower_;
        std::vector<Real> center_upper_;

        // Conservative upper bound on Dx * rx + Dw * rw.
        std::vector<Real> image_radius_;
    };

    /**
     * @brief Validates dimensions and binds the two dependencies.
     *
     * @param evaluator Certified evaluator of the concrete dynamics.
     * @param bounds_provider Absolute Jacobian-bound provider.
     * @return A configured enclosure provider or an Error.
     *
     * Validation requires:
     * - A positive state dimension.
     * - Matching state, command, and disturbance dimensions.
     * - Representable dense matrix element counts.
     *
     * Reported errors:
     * - ErrorCode::invalid_argument for a zero state dimension.
     * - ErrorCode::dimension_mismatch for differing dimensions.
     * - ErrorCode::arithmetic_overflow for unrepresentable matrix sizes.
     *
     * @pre Dependencies describe the same model and parameters.
     * @pre Neither dependency has been moved from.
     *
     * @note Does not allocate workspace or verify derivative bounds.
     */
    [[nodiscard]]
    static Result<BoundedDerivativeEnclosure> create(
        const Evaluator& evaluator,
        const BoundsProvider& bounds_provider);

    // Prevent borrowing temporary dependencies.
    static Result<BoundedDerivativeEnclosure> create(
        Evaluator&&,
        const BoundsProvider&) = delete;

    static Result<BoundedDerivativeEnclosure> create(
        const Evaluator&&,
        const BoundsProvider&) = delete;

    static Result<BoundedDerivativeEnclosure> create(
        const Evaluator&,
        BoundsProvider&&) = delete;

    static Result<BoundedDerivativeEnclosure> create(
        const Evaluator&,
        const BoundsProvider&&) = delete;

    /** @brief Copies the references to the same dependencies. */
    BoundedDerivativeEnclosure(
        const BoundedDerivativeEnclosure&) = default;

    /** @brief Preserves references to the same dependencies. */
    BoundedDerivativeEnclosure(
        BoundedDerivativeEnclosure&&) noexcept = default;

    BoundedDerivativeEnclosure& operator=(
        const BoundedDerivativeEnclosure&) = delete;

    BoundedDerivativeEnclosure& operator=(
        BoundedDerivativeEnclosure&&) = delete;

    /** @brief Returns the number of state coordinates. */
    [[nodiscard]]
    std::size_t state_dimension() const noexcept {
        return evaluator_->state_dimension();
    }

    /** @brief Returns the number of command coordinates. */
    [[nodiscard]]
    std::size_t command_dimension() const noexcept {
        return evaluator_->command_dimension();
    }

    /** @brief Returns the number of disturbance coordinates. */
    [[nodiscard]]
    std::size_t disturbance_dimension() const noexcept {
        return evaluator_->disturbance_dimension();
    }

    /**
     * @brief Creates reusable storage for enclosure computations.
     *
     * Allocates centers, radii, dense derivative matrices,
     * point-evaluation buffers, and dependency workspaces.
     *
     * @return Compatible workspace or an Error.
     *
     * Dependency errors are propagated. Allocation failures and
     * container capacity limits are reported as
     * ErrorCode::resource_exhausted where possible.
     *
     * @note Storage is O(nx * nx + nx * nw + nx + nw), in addition
     *       to dependency workspace requirements.
     * @note Error construction may itself allocate and throw.
     */
    [[nodiscard]]
    Result<Workspace> make_workspace() const;

    /**
     * @brief Computes a certified one-step reachable-set enclosure.
     *
     * @param state_box Closed box of possible current states.
     * @param command Fixed concrete command.
     * @param disturbance_box Closed box of possible disturbances.
     * @param output Destination for enclosing bounds.
     * @param workspace Compatible reusable temporary storage.
     * @return Success or an Error.
     *
     * Validates dimensions, finite inputs, ordered box bounds, and
     * workspace compatibility before computation.
     *
     * Returned derivative entries are checked for finiteness and
     * nonnegativity. These checks do not prove their validity as
     * mathematical upper bounds.
     *
     * On success:
     * - output contains f(state_box, command, disturbance_box).
     * - Both output vectors are fully written.
     * - Bounds are finite and componentwise ordered.
     * - No allocation occurs.
     *
     * Reported errors include:
     * - ErrorCode::dimension_mismatch for incorrect buffer sizes.
     * - ErrorCode::invalid_argument for nonfinite input values.
     * - ErrorCode::invalid_bounds for reversed input bounds.
     * - ErrorCode::incompatible_configuration for incompatible
     *   or moved-from workspace storage.
     * - ErrorCode::internal_invariant_violation if a dependency
     *   reports success but returns malformed bounds.
     * - ErrorCode::numerical_failure when conservative arithmetic
     *   cannot produce a finite enclosure.
     *
     * Errors from dependencies are propagated.
     *
     * @pre Output buffers do not overlap each other, inputs,
     *      or workspace storage.
     * @pre Dependency domains and derivative assumptions cover
     *      the entire supplied boxes for this command.
     *
     * @note Zero disturbance dimension is supported with empty
     *       disturbance bounds and no disturbance contribution.
     * @note On failure, output and workspace contents are unspecified.
     * @note Concurrent calls require independent output/workspace
     *       storage and dependencies safe for concurrent const calls.
     * @note Input and output views are not retained.
     * @note Error construction may allocate and throw.
     */
    [[nodiscard]]
    Result<void> enclose(
        BoxView state_box,
        ConstVectorView command,
        BoxView disturbance_box,
        MutableBoxView output,
        Workspace& workspace) const;

private:
    BoundedDerivativeEnclosure(
        const Evaluator& evaluator,
        const BoundsProvider& bounds_provider) noexcept
        : evaluator_(&evaluator),
          bounds_provider_(&bounds_provider) {}

    const Evaluator* evaluator_;
    const BoundsProvider* bounds_provider_;
};

} // namespace symbolic