/**
 * @file quantizer.hpp
 * @brief Concrete-state quantization on a uniform grid.
 */

#pragma once

#include <cstdint>
#include <span>
#include <utility>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/discretization/uniform_grid.hpp>

namespace symbolic {

/**
 * @brief Exact boundary classification of a normalized coordinate.
 *
 * Numerical uncertainty is reported as an error, never represented
 * by one of these classifications.
 */
enum class AxisBoundary : std::uint8_t {
    none,                ///< Strictly inside an interval.
    internal,            ///< Shared boundary between two intervals.
    nonperiodic_lower,   ///< Lower endpoint of a nonperiodic axis.
    nonperiodic_upper,   ///< Upper endpoint of a nonperiodic axis.
    periodic_seam        ///< Canonical lower endpoint of a periodic axis.
};

/**
 * @brief Caller-owned temporary storage for quantization.
 *
 * Every span must contain exactly grid.dimension() elements.
 * Buffers must not overlap each other or the input state.
 *
 * @note Contents are scratch data and are unspecified after failure or
 *       outside_state.
 * @note Concurrent calls must use separate workspace storage.
 * @note This structure does not allocate or validate storage.
 */
struct QuantizationWorkspace {
    /**
     * @brief Storage for the periodically normalized state.
     *
     * The quantizer rounds an unrepresentable wrapped coordinate down to
     * a canonical Real for this scratch buffer. Cell ownership and boundary
     * classifications refer to the exact coordinate.
     */
    VectorView normalized_state;

    /** @brief Storage for zero-based cell coordinates. */
    std::span<CellIndex> coordinates;

    /** @brief Storage for exact per-axis boundary classifications. */
    std::span<AxisBoundary> boundaries;
};

/**
 * @brief Default ownership policy for grid boundaries.
 *
 * Internal boundaries belong to the interval on their upper side.
 * Nonperiodic upper endpoints belong to the final interval.
 * Periodic seams belong to the first interval.
 *
 * The quantizer initializes coordinates according to these rules,
 * so this policy leaves them unchanged.
 */
struct HalfOpenBoundaryPolicy {
    /**
     * @brief Accepts the default cell coordinates.
     *
     * @param grid Grid defining the partition.
     * @param normalized_state State in the canonical domain.
     * @param boundaries Exact boundary classification for each axis.
     * @param coordinates Default zero-based cell coordinates.
     * @return Success without modifying coordinates.
     *
     * @pre Every span has grid.dimension() elements.
     * @pre The state and classifications have been validated.
     *
     * @note Does not allocate.
     */
    [[nodiscard]]
    Result<void> resolve(
        const UniformGrid& /* grid */,
        ConstVectorView /* normalized_state */,
        std::span<const AxisBoundary> /* boundaries */,
        std::span<CellIndex> /* coordinates */) const {
        return Result<void>::success();
    }
};

/**
 * @brief Maps concrete states to symbolic state identifiers.
 *
 * @tparam BoundaryPolicy Policy providing a const operation:
 * @code
 * Result<void> resolve(
 *     const UniformGrid& grid,
 *     ConstVectorView normalized_state,
 *     std::span<const AxisBoundary> boundaries,
 *     std::span<CellIndex> coordinates) const;
 * @endcode
 *
 * Before policy invocation, coordinates contain the default
 * half-open ownership choice.
 *
 * A policy may change ownership only as follows:
 * - At an internal boundary, select either adjacent interval.
 * - At a periodic seam, select the first or final interval.
 * - At a nonperiodic endpoint, retain the sole incident interval.
 * - Inside an interval, retain its coordinate.
 *
 * Policies may inspect the whole state to select a combination
 * of incident intervals. Selection must be deterministic for a
 * fixed configuration and must agree with specification labeling.
 *
 * The quantizer validates that the selected cell is incident to
 * the point. Specification compatibility is the application's
 * responsibility.
 *
 * @note Borrows the grid and owns the policy by value.
 * @note The grid must outlive this object and must not be moved
 *       while borrowed.
 * @note Concurrent calls are supported when they use independent
 *       workspaces and the policy supports concurrent const calls.
 * @note Policies must not retain views of call-local storage.
 * @note Successful quantization, including policy execution, must
 *       not allocate.
 */
template<class BoundaryPolicy = HalfOpenBoundaryPolicy>
class Quantizer {
public:
    /**
     * @brief Constructs a quantizer for an existing validated grid.
     *
     * @param grid Grid borrowed for the quantizer's lifetime.
     * @param policy Boundary policy stored by value.
     *
     * @pre grid has not been moved from.
     *
     * @note Copying or moving the supplied policy may throw.
     */
    explicit Quantizer(
        const UniformGrid& grid,
        BoundaryPolicy policy = BoundaryPolicy{})
        : grid_(&grid),
          policy_(std::move(policy)) {}

    /// @brief Prevents borrowing a temporary grid.
    Quantizer(
        UniformGrid&&,
        BoundaryPolicy = BoundaryPolicy{}) = delete;

    /// @brief Prevents borrowing a const temporary grid.
    Quantizer(
        const UniformGrid&&,
        BoundaryPolicy = BoundaryPolicy{}) = delete;

    /**
     * @brief Copies the policy and borrows the same grid.
     *
     * Available when BoundaryPolicy is copy constructible.
     */
    Quantizer(const Quantizer&) = default;

    /**
     * @brief Moves the policy and borrows the same grid.
     *
     * Available when BoundaryPolicy is move constructible.
     * The moved-from object must not be used for quantization.
     */
    Quantizer(Quantizer&&) = default;

    Quantizer& operator=(const Quantizer&) = delete;
    Quantizer& operator=(Quantizer&&) = delete;

    /** @brief Returns the borrowed grid. */
    [[nodiscard]]
    const UniformGrid& grid() const noexcept {
        return *grid_;
    }

    /**
     * @brief Maps a concrete state to its owning symbolic cell.
     *
     * @param state Concrete coordinates, interpreted as their exact
     *              represented Real values.
     * @param workspace Caller-owned temporary storage.
     * @return An ordinary StateId, outside_state, or an Error.
     *
     * The operation:
     * 1. Validates dimensions and finiteness of every input component.
     * 2. Returns outside_state if a nonperiodic coordinate is outside
     *    its closed axis interval.
     * 3. Normalizes periodic coordinates into [lower, upper).
     * 4. Certifies default cell coordinates and boundary classifications.
     * 5. Applies the boundary policy if any boundary is present.
     * 6. Validates the policy's choice and encodes the selected cell.
     *
     * An upper periodic endpoint maps to the lower endpoint.
     * Coordinates already in the canonical interval remain unchanged.
     *
     * Classification refers to exact grid boundaries, not conservative
     * bounds returned by UniformGrid::cell_bounds(). Arbitrary epsilon
     * tolerances must not determine ownership.
     *
     * Custom boundary policies receive exact normalized observations.
     * If a custom policy must resolve ownership and any wrapped coordinate
     * is unrepresentable, the quantizer reports numerical_failure.
     *
     * Reported errors include:
     * - ErrorCode::dimension_mismatch for incorrect span sizes.
     * - ErrorCode::invalid_argument for nonfinite input coordinates.
     * - ErrorCode::numerical_failure when normalization or classification
     *   cannot be certified.
     * - ErrorCode::internal_invariant_violation if the policy reports
     *   success but selects a nonincident or out-of-range cell.
     *
     * Errors reported by the boundary policy are propagated.
     *
     * @pre Workspace buffers do not overlap each other or state.
     * @pre The grid and policy satisfy their lifetime requirements.
     *
     * @note outside_state is a successful geometric classification,
     *       never a substitute for an error.
     * @note The input state is not modified.
     * @note Workspace contents are unspecified on failure.
     * @note No allocation occurs on success. Error construction may
     *       allocate and may throw.
     */
    [[nodiscard]]
    Result<StateId> quantize(
        ConstVectorView state,
        QuantizationWorkspace workspace) const;

private:
    const UniformGrid* grid_;
    BoundaryPolicy policy_;
};

} // namespace symbolic

#include <symbolic/discretization/quantizer.tpp>
