/**
 * @file command_set.hpp
 * @brief Cartesian-product command spaces and command concretization.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>

namespace symbolic {

/**
 * @brief An owning representation of a finite Cartesian command space.
 *
 * Given nonempty coordinate sets U_0, ..., U_(n-1), represents
 * their Cartesian product without storing every command vector.
 *
 * Values retain their supplied order. The first coordinate varies
 * fastest when enumerating commands.
 *
 * For zero-based coordinate indices k_i and coordinate sizes N_i,
 * the corresponding command identifier is:
 *
 * @code
 * id = 1 + k_0 + N_0 * k_1 + N_0 * N_1 * k_2 + ...
 * @endcode
 *
 * Valid identifiers range from 1 through command_count().
 * Identifier 0 is invalid.
 *
 * Storage is proportional to the sum of coordinate sizes, rather
 * than their product.
 *
 * @note Instances expose no mutation of their configuration.
 * @note Concurrent read operations are supported when callers use
 *       independent output buffers.
 * @note Moved-from instances must not be queried or copied.
 */
class CartesianCommandSet {
public:
    /**
     * @brief Copies and validates the admissible coordinate values.
     *
     * @param coordinate_values One view per input coordinate.
     * @return A validated command set, or an Error.
     *
     * Validation requires:
     * - At least one input coordinate.
     * - At least one admissible value per coordinate.
     * - Finite values.
     * - No duplicate values within a coordinate.
     * - A total command count representable by std::uint64_t.
     * - Representable storage sizes.
     *
     * Duplicate detection uses numerical equality of stored values;
     * positive and negative zero therefore count as duplicates.
     *
     * Input values are neither sorted nor deduplicated. Their supplied
     * order determines command identifiers.
     *
     * Reported errors include:
     * - ErrorCode::invalid_argument for empty coordinate sets,
     *   nonfinite values, or duplicate values.
     * - ErrorCode::numerical_failure if gradual underflow is unavailable
     *   for comparing command values.
     * - ErrorCode::arithmetic_overflow for unrepresentable counts
     *   or storage-size arithmetic.
     * - ErrorCode::resource_exhausted for storage allocation failure
     *   or container capacity limits.
     *
     * @note Input views need remain valid only during this call.
     *       The resulting object owns copies of all values.
     * @note Constructing an Error may itself allocate and throw.
     */
    [[nodiscard]]
    static Result<CartesianCommandSet> create(
        std::span<const ConstVectorView> coordinate_values);

    /** @brief Copies the complete command-space configuration. */
    CartesianCommandSet(const CartesianCommandSet&) = default;

    /** @brief Transfers ownership of the configuration. */
    CartesianCommandSet(CartesianCommandSet&&) noexcept = default;

    CartesianCommandSet& operator=(
        const CartesianCommandSet&) = delete;

    CartesianCommandSet& operator=(
        CartesianCommandSet&&) = delete;

    /** @brief Returns the number of input coordinates. */
    [[nodiscard]]
    std::size_t dimension() const noexcept {
        return offsets_.size() - 1;
    }

    /** @brief Returns the number of admissible command vectors. */
    [[nodiscard]]
    std::uint64_t command_count() const noexcept {
        return command_count_;
    }

    /**
     * @brief Writes the concrete command associated with an identifier.
     *
     * Implements the concretization map p from symbolic commands
     * to concrete input vectors.
     *
     * @param id Command identifier in [1, command_count()].
     * @param output Destination containing dimension() elements.
     * @return Success, or an Error describing invalid input.
     *
     * Reported errors:
     * - ErrorCode::dimension_mismatch if output has the wrong size.
     * - ErrorCode::invalid_identifier if id is zero or exceeds
     *   command_count().
     *
     * On success, every output element is copied from the corresponding
     * stored coordinate set. No interpolation or rounding is performed.
     *
     * @note Output remains unchanged on validation failure.
     * @note Does not allocate on success.
     * @note Requires time proportional to dimension().
     */
    [[nodiscard]]
    Result<void> command(
        CommandId id,
        VectorView output) const;

private:
    /**
     * @brief Constructs an instance from validated owned storage.
     *
     * @param values Concatenated coordinate value arrays.
     * @param offsets Coordinate boundaries within values.
     * @param command_count Product of coordinate sizes.
     *
     * @pre offsets contains dimension + 1 entries, starts at zero,
     *      is strictly increasing, and ends at values.size().
     * @pre Every coordinate contains finite, distinct values.
     * @pre command_count is the checked product of coordinate sizes.
     */
    CartesianCommandSet(
        std::vector<Real> values,
        std::vector<std::size_t> offsets,
        std::uint64_t command_count) noexcept;

    /** @brief Admissible values, concatenated in coordinate order. */
    std::vector<Real> values_;

    /**
     * @brief Boundaries delimiting each coordinate's values.
     *
     * Coordinate i occupies [offsets_[i], offsets_[i + 1]).
     */
    std::vector<std::size_t> offsets_;

    /** @brief Checked number of commands in the Cartesian product. */
    std::uint64_t command_count_;
};

}