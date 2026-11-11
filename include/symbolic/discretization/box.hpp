/**
 * @file box.hpp
 * @brief Non-owning views of axis-aligned box bounds.
 */

#pragma once

#include <symbolic/core/views.hpp>

namespace symbolic {

/**
 * @brief Read-only view of an axis-aligned closed box.
 *
 * Represents the Cartesian product of the intervals
 * [lower[i], upper[i]].
 *
 * A valid finite box has equally sized lower and upper vectors,
 * finite endpoints, and lower[i] <= upper[i] in every dimension.
 * Degenerate intervals are permitted.
 *
 * @note This structure does not validate its bounds.
 * @note The referenced storage must remain valid throughout use.
 *       Other aliases may modify that storage.
 * @note Closed box bounds do not specify ownership of shared grid
 *       boundaries; that responsibility belongs to the quantizer.
 */
struct BoxView {
    /** @brief Lower bound in each dimension. */
    ConstVectorView lower;

    /** @brief Upper bound in each dimension. */
    ConstVectorView upper;
};

/**
 * @brief Writable view of axis-aligned box bounds.
 *
 * Provides caller-owned buffers for operations that produce or
 * modify a box. Both vectors must have the dimension required by
 * the operation. Output operations may overwrite their contents.
 *
 * @note This structure performs no allocation or validation.
 * @note The referenced storage must remain valid throughout use.
 * @note Operations requiring independent output buffers require
 *       lower and upper not to overlap.
 * @note When used as output storage, the bounds need only describe
 *       a valid box after the producing operation succeeds.
 */
struct MutableBoxView {
    /** @brief Writable lower bound in each dimension. */
    VectorView lower;

    /** @brief Writable upper bound in each dimension. */
    VectorView upper;

    /**
     * @brief Creates a read-only view of the same bound buffers.
     *
     * @return A BoxView referencing the existing storage.
     *
     * @note Does not copy elements, allocate storage, validate bounds,
     *       or extend the storage lifetime. Mutable aliases remain
     *       able to modify the underlying elements.
     */
    [[nodiscard]]
    constexpr BoxView as_const() const noexcept {
        return {lower, upper};
    }
};

} 