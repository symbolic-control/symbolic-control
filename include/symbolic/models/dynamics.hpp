/**
 * @file dynamics.hpp
 * @brief Interface requirements for discrete-time concrete dynamics.
 */

#pragma once

#include <concepts>
#include <cstddef>

#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>

namespace symbolic {

/**
 * @brief Requirements for a discrete-time continuous-state model.
 *
 * A model describes the dynamics:
 *
 * @code
 * next_state = f(state, command, disturbance);
 * @endcode
 *
 * Required dimension queries:
 * - state_dimension(): number of state coordinates.
 * - command_dimension(): number of input coordinates.
 * - disturbance_dimension(): number of disturbance coordinates.
 *
 * Dimensions must remain constant throughout the model's use.
 * The state dimension must be positive. A disturbance dimension
 * of zero represents a model without disturbances.
 *
 * Required evaluation operation:
 *
 * @code
 * Result<void> evaluate(
 *     ConstVectorView state,
 *     ConstVectorView command,
 *     ConstVectorView disturbance,
 *     VectorView next_state) const;
 * @endcode
 *
 * Evaluation contract:
 * - state and next_state have state_dimension() elements.
 * - command has command_dimension() elements.
 * - disturbance has disturbance_dimension() elements.
 * - Every input component is finite.
 * - Inputs belong to the model's documented evaluation domain.
 * - next_state does not overlap any input buffer.
 *
 * On success:
 * - Every next_state element has been written.
 * - Every next_state element is finite.
 * - The output represents one step of the model, subject to its
 *   documented numerical evaluation accuracy.
 *
 * On failure, next_state contents are unspecified.
 *
 * Expected error categories:
 * - ErrorCode::dimension_mismatch for incorrect buffer dimensions.
 * - ErrorCode::invalid_argument for nonfinite inputs or detected
 *   violations of the model's evaluation domain.
 * - ErrorCode::numerical_failure when evaluation cannot produce
 *   a valid finite result.
 *
 * The evaluation domain and the abstraction's state domain are
 * distinct. A finite next state outside the abstraction domain
 * is a valid result and must not be clipped or rejected merely
 * because it lies outside that domain.
 *
 * Periodic normalization belongs to discretization. Evaluation
 * returns the coordinate representation specified by the model,
 * which may lie outside the canonical periodic interval.
 *
 * @note This concept checks signatures only. Implementations must
 *       satisfy the semantic requirements described above.
 * @note Inputs are not modified, and their views are not retained.
 * @note Successful evaluation must not allocate. Model-specific
 *       setup and storage allocation occur before evaluation.
 * @note Concurrent evaluations require independent output buffers
 *       and a model implementation safe for concurrent const calls.
 * @note Ordinary evaluation does not provide certified numerical
 *       bounds and must not alone justify abstraction soundness.
 * @note Error construction may allocate and throw.
 */
template<class Model>
concept DynamicsModel =
    requires(
        const Model& model,
        ConstVectorView state,
        ConstVectorView command,
        ConstVectorView disturbance,
        VectorView next_state)
{
    { model.state_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { model.command_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { model.disturbance_dimension() }
        noexcept -> std::same_as<std::size_t>;

    { model.evaluate(
        state,
        command,
        disturbance,
        next_state) }
        -> std::same_as<Result<void>>;
};

}