/**
 * @file monotone.tpp
 * @brief Definitions of the MonotoneEnclosure operations.
 *
 * Included at the end of monotone.hpp. Do not compile this file
 * as a separate translation unit.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <new>
#include <stdexcept>
#include <utility>
#include <vector>

#include <symbolic/core/certified_numerics.hpp>
#include <symbolic/reachability/enclosure_checks.hpp>

namespace symbolic {

template<CertifiedDynamicsEvaluator Evaluator>
    requires std::move_constructible<typename Evaluator::Workspace>
Result<typename MonotoneEnclosure<Evaluator>::Workspace>
MonotoneEnclosure<Evaluator>::make_workspace() const
{
    using Output = Result<Workspace>;

    try {
        auto evaluator_workspace = evaluator_->make_workspace();

        if (!evaluator_workspace) {
            return Output::failure(
                std::move(evaluator_workspace).error());
        }

        std::vector<Real> lower(state_dimension());
        std::vector<Real> upper(state_dimension());

        return Output::success(Workspace{
            evaluator_,
            std::move(evaluator_workspace).value(),
            std::move(lower),
            std::move(upper)
        });
    } catch (const std::bad_alloc&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "MonotoneEnclosure::make_workspace",
            "Unable to allocate corner-evaluation storage."
        });
    } catch (const std::length_error&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "MonotoneEnclosure::make_workspace",
            "Corner-evaluation storage exceeds container capacity."
        });
    }
}

template<CertifiedDynamicsEvaluator Evaluator>
    requires std::move_constructible<typename Evaluator::Workspace>
Result<void> MonotoneEnclosure<Evaluator>::enclose(
    BoxView state_box,
    ConstVectorView command,
    BoxView disturbance_box,
    MutableBoxView output,
    Workspace& workspace) const
{
    const std::size_t state_size = state_dimension();

    Result<void> request = detail::validate_enclosure_request(
        "MonotoneEnclosure::enclose",
        {state_size, command_dimension(), disturbance_dimension()},
        state_box,
        command,
        disturbance_box,
        output);

    if (!request) {
        return request;
    }

    // A moved-from workspace keeps its evaluator pointer but loses its
    // buffers, so the pointer comparison alone would not detect it.
    if (workspace.evaluator_ != evaluator_ ||
        workspace.lower_.size() != state_size ||
        workspace.upper_.size() != state_size) {
        return Result<void>::failure({
            ErrorCode::incompatible_configuration,
            "MonotoneEnclosure::enclose",
            "The workspace is moved-from or belongs to another evaluator."
        });
    }

    const MutableBoxView corner{workspace.lower_, workspace.upper_};

    Result<void> lowest = evaluator_->evaluate_enclosed(
        state_box.lower,
        command,
        disturbance_box.lower,
        corner,
        workspace.evaluator_workspace_);

    if (!lowest) {
        return lowest;
    }

    std::copy(
        workspace.lower_.begin(),
        workspace.lower_.end(),
        output.lower.begin());

    Result<void> highest = evaluator_->evaluate_enclosed(
        state_box.upper,
        command,
        disturbance_box.upper,
        corner,
        workspace.evaluator_workspace_);

    if (!highest) {
        return highest;
    }

    std::copy(
        workspace.upper_.begin(),
        workspace.upper_.end(),
        output.upper.begin());

    // Reversed bounds here mean the dynamics are not monotone as declared
    // or the evaluator is faulty. Ordered bounds do not prove monotonicity.
    for (std::size_t i = 0; i < state_size; ++i) {
        if (!std::isfinite(output.lower[i]) ||
            !std::isfinite(output.upper[i]) ||
            output.lower[i] > output.upper[i]) {
            return Result<void>::failure({
                ErrorCode::numerical_failure,
                "MonotoneEnclosure::enclose",
                "Corner results do not form a finite, ordered enclosure."
            });
        }
    }

    return Result<void>::success();
}

} // namespace symbolic
