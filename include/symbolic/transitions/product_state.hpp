/**
 * @file product_state.hpp
 * @brief Encoding of physical-state and automaton-memory pairs.
 */

#pragma once

#include <cstdint>
#include <optional>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>

namespace symbolic {

/**
 * @brief Physical symbolic state paired with automaton memory.
 *
 * In synthesis and controller execution, automaton denotes memory
 * after consuming the label of physical.
 *
 * @note Encoding performs no label lookup or automaton transition.
 * @note This aggregate does not validate its identifiers.
 */
struct ProductState {
    StateId physical;
    AutomatonStateId automaton;

    bool operator==(const ProductState&) const = default;
};

/**
 * @brief Arithmetic encoding of a finite product-state universe.
 *
 * Let m be the number of ordinary physical states and n the number
 * of automaton states.
 *
 * Ordinary pairs are encoded as:
 *
 *     identifier = physical.value + m * automaton.value.
 *
 * Valid component identifiers:
 * - physical: 1 through m.
 * - automaton: 0 through n - 1.
 *
 * Ordinary product identifiers range from 1 through m * n.
 * Physical states vary fastest.
 *
 * Identifier zero represents one absorbing outside state.
 * All valid pairs with physical == outside_state map to zero.
 * That collapse intentionally discards automaton memory.
 *
 * @note Stores counts only; no per-state storage is allocated.
 * @note Encoded identifiers use StateId so existing state-set and
 *       synthesis interfaces can operate on the product universe.
 * @note Physical and product StateIds are not interchangeable.
 *       Their associated universe identities must remain distinct.
 * @note This object defines numbering, not transitions, acceptance,
 *       labeling, or physical admissibility.
 */
class ProductStateSpace {
public:
    /**
     * @brief Validates counts and constructs the product encoding.
     *
     * @param physical_state_count Number of ordinary physical states.
     * @param automaton_state_count Number of automaton states.
     * @return A validated encoding or an Error.
     *
     * Validation requires:
     * - physical_state_count > 0.
     * - automaton_state_count is in [1, 2^32].
     * - Their product is representable by std::uint64_t.
     *
     * Reports:
     * - ErrorCode::invalid_argument for invalid component counts.
     * - ErrorCode::arithmetic_overflow for an unrepresentable product.
     *
     * @note The product excludes the reserved outside identifier.
     * @note Consumers requiring storage for product_count + 1 must
     *       independently check that addition and their storage limits.
     * @note Does not allocate on success.
     */
    [[nodiscard]]
    static Result<ProductStateSpace> create(
        std::uint64_t physical_state_count,
        std::uint64_t automaton_state_count);

    ProductStateSpace(const ProductStateSpace&) = default;
    ProductStateSpace(ProductStateSpace&&) noexcept = default;

    ProductStateSpace& operator=(const ProductStateSpace&) = delete;
    ProductStateSpace& operator=(ProductStateSpace&&) = delete;

    /** @brief Returns the number of ordinary physical states. */
    [[nodiscard]]
    std::uint64_t physical_state_count() const noexcept {
        return physical_state_count_;
    }

    /** @brief Returns the number of automaton states. */
    [[nodiscard]]
    std::uint64_t automaton_state_count() const noexcept {
        return automaton_state_count_;
    }

    /**
     * @brief Returns the number of ordinary product states.
     *
     * This is also the maximum valid encoded identifier.
     */
    [[nodiscard]]
    std::uint64_t ordinary_state_count() const noexcept {
        return product_state_count_;
    }

    /**
     * @brief Encodes a physical-state and automaton-memory pair.
     *
     * @param state Components to encode.
     * @return Encoded StateId or ErrorCode::invalid_identifier.
     *
     * Validates both components before encoding, including the
     * automaton identifier when physical == outside_state.
     *
     * Ordinary physical states use:
     *
     *     physical.value + physical_state_count() * automaton.value.
     *
     * A valid pair with physical == outside_state returns outside_state.
     *
     * @note Does not consume a label or check acceptance.
     * @note Constant-time and allocation-free on success.
     */
    [[nodiscard]]
    Result<StateId> encode(ProductState state) const;

    /**
     * @brief Decodes an encoded product identifier.
     *
     * @param state Identifier in [0, ordinary_state_count()].
     * @return An ordinary pair, an empty optional for outside_state,
     *         or ErrorCode::invalid_identifier.
     *
     * For a nonzero identifier, let offset = state.value - 1:
     *
     *     physical.value  = offset % physical_state_count() + 1
     *     automaton.value = offset / physical_state_count().
     *
     * Identifier zero has no unique component pair because all
     * physical outside-state pairs are collapsed.
     *
     * @note An empty optional is a valid outside-state result,
     *       not a computation failure.
     * @note Constant-time and allocation-free on success.
     */
    [[nodiscard]]
    Result<std::optional<ProductState>> decode(StateId state) const;

private:
    /** @brief Constructs from validated counts. */
    ProductStateSpace(
        std::uint64_t physical_state_count,
        std::uint64_t automaton_state_count,
        std::uint64_t product_state_count) noexcept
        : physical_state_count_(physical_state_count),
          automaton_state_count_(automaton_state_count),
          product_state_count_(product_state_count) {}

    std::uint64_t physical_state_count_;
    std::uint64_t automaton_state_count_;
    std::uint64_t product_state_count_;
};

} // namespace symbolic