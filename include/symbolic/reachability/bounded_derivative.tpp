/**
 * @file bounded_derivative.tpp
 * @brief Definitions of the BoundedDerivativeEnclosure operations.
 *
 * Included at the end of bounded_derivative.hpp. Do not compile this
 * file as a separate translation unit.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <new>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>

#include <symbolic/core/certified_numerics.hpp>
#include <symbolic/reachability/enclosure_checks.hpp>

namespace symbolic {

namespace detail {

/**
 * @brief Writes a representable center of each interval and a covering radius.
 *
 * The mean-value bound holds around any point of the box, so the center
 * need not be the exact midpoint. Rounding the midpoint therefore costs
 * nothing, provided the radius is measured from the rounded center:
 *
 *     radius[i] >= max(center[i] - lower[i], upper[i] - center[i]).
 *
 * @pre All spans have the same size and the box is finite and ordered.
 *
 * @note A radius can overflow to infinity. It then makes the final
 *       enclosure nonfinite, which enclose() reports as a failure.
 */
inline void center_and_radius(
    BoxView box,
    VectorView center,
    VectorView radius) noexcept
{
    for (std::size_t i = 0; i < center.size(); ++i) {
        // std::midpoint cannot overflow, unlike (lower + upper) / 2.
        center[i] = std::midpoint(box.lower[i], box.upper[i]);

        radius[i] = std::max(
            sub_up(center[i], box.lower[i]),
            sub_up(box.upper[i], center[i]));
    }
}

/** @brief Returns whether every entry is a valid absolute derivative bound. */
[[nodiscard]]
inline bool valid_derivative_bounds(ConstVectorView bounds) noexcept
{
    for (Real bound : bounds) {
        if (!std::isfinite(bound) || bound < 0) {
            return false;
        }
    }

    return true;
}

} // namespace detail

template<
    CertifiedDynamicsEvaluator Evaluator,
    DerivativeBoundsProvider BoundsProvider>
    requires std::move_constructible<typename Evaluator::Workspace>
BoundedDerivativeEnclosure<Evaluator, BoundsProvider>::Workspace::Workspace(
    const Evaluator* evaluator,
    const BoundsProvider* bounds_provider,
    typename Evaluator::Workspace evaluator_workspace,
    typename BoundsProvider::Workspace bounds_workspace)
    : evaluator_(evaluator),
      bounds_provider_(bounds_provider),
      evaluator_workspace_(std::move(evaluator_workspace)),
      bounds_workspace_(std::move(bounds_workspace)) {}

template<
    CertifiedDynamicsEvaluator Evaluator,
    DerivativeBoundsProvider BoundsProvider>
    requires std::move_constructible<typename Evaluator::Workspace>
Result<BoundedDerivativeEnclosure<Evaluator, BoundsProvider>>
BoundedDerivativeEnclosure<Evaluator, BoundsProvider>::create(
    const Evaluator& evaluator,
    const BoundsProvider& bounds_provider)
{
    using Output = Result<BoundedDerivativeEnclosure>;

    const std::size_t state_size = evaluator.state_dimension();
    const std::size_t disturbance_size = evaluator.disturbance_dimension();

    if (state_size == 0) {
        return Output::failure({
            ErrorCode::invalid_argument,
            "BoundedDerivativeEnclosure::create",
            "The state dimension must be positive."
        });
    }

    if (bounds_provider.state_dimension() != state_size ||
        bounds_provider.command_dimension() !=
            evaluator.command_dimension() ||
        bounds_provider.disturbance_dimension() != disturbance_size) {
        return Output::failure({
            ErrorCode::dimension_mismatch,
            "BoundedDerivativeEnclosure::create",
            "The evaluator and bounds provider dimensions differ."
        });
    }

    constexpr std::size_t max_size =
        std::numeric_limits<std::size_t>::max();

    if (state_size > max_size / state_size ||
        (disturbance_size != 0 &&
         state_size > max_size / disturbance_size)) {
        return Output::failure({
            ErrorCode::arithmetic_overflow,
            "BoundedDerivativeEnclosure::create",
            "The derivative matrices exceed the representable size."
        });
    }

    return Output::success(
        BoundedDerivativeEnclosure{evaluator, bounds_provider});
}

template<
    CertifiedDynamicsEvaluator Evaluator,
    DerivativeBoundsProvider BoundsProvider>
    requires std::move_constructible<typename Evaluator::Workspace>
Result<typename BoundedDerivativeEnclosure<
    Evaluator,
    BoundsProvider>::Workspace>
BoundedDerivativeEnclosure<Evaluator, BoundsProvider>::make_workspace() const
{
    using Output = Result<Workspace>;

    const std::size_t state_size = state_dimension();
    const std::size_t disturbance_size = disturbance_dimension();

    try {
        auto evaluator_workspace = evaluator_->make_workspace();

        if (!evaluator_workspace) {
            return Output::failure(
                std::move(evaluator_workspace).error());
        }

        auto bounds_workspace = bounds_provider_->make_workspace();

        if (!bounds_workspace) {
            return Output::failure(std::move(bounds_workspace).error());
        }

        Workspace workspace{
            evaluator_,
            bounds_provider_,
            std::move(evaluator_workspace).value(),
            std::move(bounds_workspace).value()
        };

        workspace.state_center_.resize(state_size);
        workspace.disturbance_center_.resize(disturbance_size);
        workspace.state_radius_.resize(state_size);
        workspace.disturbance_radius_.resize(disturbance_size);
        workspace.state_derivative_bounds_.resize(state_size * state_size);
        workspace.disturbance_derivative_bounds_.resize(
            state_size * disturbance_size);
        workspace.center_lower_.resize(state_size);
        workspace.center_upper_.resize(state_size);
        workspace.image_radius_.resize(state_size);

        return Output::success(std::move(workspace));
    } catch (const std::bad_alloc&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "BoundedDerivativeEnclosure::make_workspace",
            "Unable to allocate enclosure storage."
        });
    } catch (const std::length_error&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "BoundedDerivativeEnclosure::make_workspace",
            "Enclosure storage exceeds container capacity."
        });
    }
}

template<
    CertifiedDynamicsEvaluator Evaluator,
    DerivativeBoundsProvider BoundsProvider>
    requires std::move_constructible<typename Evaluator::Workspace>
Result<void> BoundedDerivativeEnclosure<Evaluator, BoundsProvider>::enclose(
    BoxView state_box,
    ConstVectorView command,
    BoxView disturbance_box,
    MutableBoxView output,
    Workspace& workspace) const
{
    const std::size_t state_size = state_dimension();
    const std::size_t disturbance_size = disturbance_dimension();

    Result<void> request = detail::validate_enclosure_request(
        "BoundedDerivativeEnclosure::enclose",
        {state_size, command_dimension(), disturbance_size},
        state_box,
        command,
        disturbance_box,
        output);

    if (!request) {
        return request;
    }

    // A moved-from workspace keeps its pointers but loses its buffers.
    if (workspace.evaluator_ != evaluator_ ||
        workspace.bounds_provider_ != bounds_provider_ ||
        workspace.image_radius_.size() != state_size) {
        return Result<void>::failure({
            ErrorCode::incompatible_configuration,
            "BoundedDerivativeEnclosure::enclose",
            "The workspace is moved-from or has different dependencies."
        });
    }

    detail::center_and_radius(
        state_box,
        workspace.state_center_,
        workspace.state_radius_);

    detail::center_and_radius(
        disturbance_box,
        workspace.disturbance_center_,
        workspace.disturbance_radius_);

    Result<void> derivative_bounds = bounds_provider_->bound(
        state_box,
        command,
        disturbance_box,
        MutableDerivativeBoundsView{
            workspace.state_derivative_bounds_,
            workspace.disturbance_derivative_bounds_
        },
        workspace.bounds_workspace_);

    if (!derivative_bounds) {
        return derivative_bounds;
    }

    if (!detail::valid_derivative_bounds(
            workspace.state_derivative_bounds_) ||
        !detail::valid_derivative_bounds(
            workspace.disturbance_derivative_bounds_)) {
        return Result<void>::failure({
            ErrorCode::internal_invariant_violation,
            "BoundedDerivativeEnclosure::enclose",
            "Derivative bounds must be finite and nonnegative."
        });
    }

    Result<void> center_image = evaluator_->evaluate_enclosed(
        workspace.state_center_,
        command,
        workspace.disturbance_center_,
        MutableBoxView{workspace.center_lower_, workspace.center_upper_},
        workspace.evaluator_workspace_);

    if (!center_image) {
        return center_image;
    }

    if (!all_finite(workspace.center_lower_) ||
        !all_finite(workspace.center_upper_) ||
        !bounds_ordered(workspace.center_lower_, workspace.center_upper_)) {
        return Result<void>::failure({
            ErrorCode::internal_invariant_violation,
            "BoundedDerivativeEnclosure::enclose",
            "The evaluator returned malformed center bounds."
        });
    }

    // Row i of Dx * rx + Dw * rw. Every term is nonnegative, so rounding
    // each product and each sum upward bounds the exact row sum from above.
    // An overflowed radius yields infinity or NaN here, and the finiteness
    // check below turns either into a failure.
    for (std::size_t i = 0; i < state_size; ++i) {
        Real radius = 0;

        for (std::size_t j = 0; j < state_size; ++j) {
            radius = add_up(radius, mul_up(
                workspace.state_derivative_bounds_[i * state_size + j],
                workspace.state_radius_[j]));
        }

        for (std::size_t k = 0; k < disturbance_size; ++k) {
            radius = add_up(radius, mul_up(
                workspace.disturbance_derivative_bounds_[
                    i * disturbance_size + k],
                workspace.disturbance_radius_[k]));
        }

        workspace.image_radius_[i] = radius;
    }

    for (std::size_t i = 0; i < state_size; ++i) {
        output.lower[i] = sub_down(
            workspace.center_lower_[i],
            workspace.image_radius_[i]);

        output.upper[i] = add_up(
            workspace.center_upper_[i],
            workspace.image_radius_[i]);

        if (!std::isfinite(output.lower[i]) ||
            !std::isfinite(output.upper[i])) {
            return Result<void>::failure({
                ErrorCode::numerical_failure,
                "BoundedDerivativeEnclosure::enclose",
                "The enclosure exceeds the representable range."
            });
        }
    }

    return Result<void>::success();
}

} // namespace symbolic
