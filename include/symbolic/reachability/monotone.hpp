/**
 * @file monotone.hpp
 * @brief Reachable-set enclosures for componentwise monotone dynamics.
 */

#pragma once

#include <concepts>
#include <cstddef>
#include <utility>
#include <vector>

#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/discretization/box.hpp>
#include <symbolic/models/certified_dynamics.hpp>

namespace symbolic {

/**
 * @brief Explicit user assertion of componentwise nondecreasing dynamics.
 *
 * For every supported fixed command u, the user asserts:
 *
 *     x <= x' and w <= w'
 *         imply f(x, u, w) <= f(x', u, w').
 *
 * The assertion must hold throughout every state and disturbance
 * box submitted to the provider, including their boundaries.
 *
 * @note This tag records acceptance of a mathematical obligation.
 *       It does not prove or numerically verify the property.
 */
struct AssumeComponentwiseMonotone {
    explicit constexpr AssumeComponentwiseMonotone() noexcept = default;
};

/**
 * @brief Certified box enclosure using two corner evaluations.
 *
 * @tparam Evaluator Certified evaluator for the concrete dynamics.
 *
 * For state box [x_lower, x_upper] and disturbance box
 * [w_lower, w_upper], evaluates:
 *
 *     f(x_lower, command, w_lower)
 *     f(x_upper, command, w_upper)
 *
 * The result uses the certified lower bounds of the first
 * evaluation and certified upper bounds of the second.
 *
 * @note Borrows the evaluator. The evaluator must outlive this
 *       provider and its workspaces and must not be moved or
 *       reconfigured while they are in use.
 * @note Monotonicity is assumed from the user's declaration.
 * @note Output is not clipped or periodically normalized.
 */
template<CertifiedDynamicsEvaluator Evaluator>
    requires std::move_constructible<typename Evaluator::Workspace>
class MonotoneEnclosure {
public:
    /**
     * @brief Reusable storage for certified corner evaluation.
     *
     * Created by make_workspace(). Each concurrent call requires
     * a separate workspace.
     *
     * Compatible with providers borrowing the same unchanged
     * evaluator instance.
     */
    class Workspace {
    public:
        Workspace(const Workspace&) = delete;
        Workspace& operator=(const Workspace&) = delete;

        Workspace(Workspace&&) = default;
        Workspace& operator=(Workspace&&) = delete;

    private:
        friend class MonotoneEnclosure;

        Workspace(
            const Evaluator* evaluator,
            typename Evaluator::Workspace evaluator_workspace,
            std::vector<Real> lower,
            std::vector<Real> upper)
            : evaluator_(evaluator),
              evaluator_workspace_(std::move(evaluator_workspace)),
              lower_(std::move(lower)),
              upper_(std::move(upper)) {}

        const Evaluator* evaluator_;
        typename Evaluator::Workspace evaluator_workspace_;

        // Reused for both certified corner evaluations.
        std::vector<Real> lower_;
        std::vector<Real> upper_;
    };

    /**
     * @brief Binds an evaluator and accepts the user's assertion.
     *
     * @param evaluator Certified evaluator borrowed by this provider.
     * @param assumption Explicit assertion of supported monotonicity.
     *
     * @pre evaluator has a positive state dimension.
     * @pre evaluator satisfies its documented semantic contract.
     * @pre The asserted property holds on all submitted boxes.
     *
     * @note Does not allocate or perform numerical analysis.
     */
    explicit MonotoneEnclosure(
        const Evaluator& evaluator,
        AssumeComponentwiseMonotone /* assumption */) noexcept
        : evaluator_(&evaluator) {}

    /// @brief Prevents borrowing a temporary evaluator.
    MonotoneEnclosure(
        Evaluator&&,
        AssumeComponentwiseMonotone) = delete;

    /// @brief Prevents borrowing a const temporary evaluator.
    MonotoneEnclosure(
        const Evaluator&&,
        AssumeComponentwiseMonotone) = delete;

    MonotoneEnclosure(const MonotoneEnclosure&) = default;
    MonotoneEnclosure(MonotoneEnclosure&&) noexcept = default;

    MonotoneEnclosure& operator=(const MonotoneEnclosure&) = delete;
    MonotoneEnclosure& operator=(MonotoneEnclosure&&) = delete;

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
     * @brief Allocates reusable corner-evaluation storage.
     *
     * @return Compatible workspace or an Error.
     *
     * Creates the evaluator's workspace and two state-sized buffers.
     * Evaluator errors are propagated. Storage allocation failures
     * are reported as ErrorCode::resource_exhausted where possible.
     *
     * @note Error construction may itself allocate and throw.
     */
    [[nodiscard]]
    Result<Workspace> make_workspace() const;

    /**
     * @brief Computes a certified one-step enclosing box.
     *
     * @param state_box Closed box of possible current states.
     * @param command Fixed concrete command.
     * @param disturbance_box Closed box of possible disturbances.
     * @param output Caller-owned destination for enclosing bounds.
     * @param workspace Compatible reusable temporary storage.
     * @return Success or an Error.
     *
     * Validates dimensions, finite inputs, ordered bounds, and
     * workspace compatibility before corner evaluation.
     *
     * On success:
     * - output contains f(state_box, command, disturbance_box).
     * - Both output vectors are fully written.
     * - Bounds are finite and componentwise ordered.
     * - No allocation occurs.
     *
     * Reported errors include:
     * - ErrorCode::dimension_mismatch for incorrect dimensions.
     * - ErrorCode::invalid_argument for nonfinite inputs.
     * - ErrorCode::invalid_bounds for reversed input bounds.
     * - ErrorCode::incompatible_configuration for incompatible
     *   or moved-from workspace storage.
     * - ErrorCode::numerical_failure if certified corner results
     *   cannot produce a finite, ordered enclosure.
     *
     * Errors from the certified evaluator are propagated.
     *
     * @pre Output buffers do not overlap each other, the inputs,
     *      or workspace storage.
     * @pre The model and monotonicity assumptions cover the entire
     *      supplied boxes for this command.
     *
     * @note An ordered result does not prove monotonicity.
     * @note On failure, output and workspace contents are unspecified.
     * @note Concurrent calls require independent buffers and
     *       workspaces and an evaluator supporting concurrent calls.
     */
    [[nodiscard]]
    Result<void> enclose(
        BoxView state_box,
        ConstVectorView command,
        BoxView disturbance_box,
        MutableBoxView output,
        Workspace& workspace) const;

private:
    const Evaluator* evaluator_;
};

}
