/**
 * @file region_set.hpp
 * @brief Construction of symbolic sets from whole-cell classifications.
 */

#pragma once

#include <concepts>
#include <cstdint>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/state_set.hpp>
#include <symbolic/specifications/state_region.hpp>

namespace symbolic {

/**
 * @brief Treatment of unresolved whole-cell classifications.
 */
enum class RegionSetMode {
    /**
     * Require a definite classification for every ordinary cell.
     *
     * Encountering an unresolved cell returns an Error.
     */
    require_exact,

    /**
     * Include only cells certified as contained.
     *
     * Unresolved cells are excluded and counted in the result.
     * Definite computation failures still return Error.
     */
    certified_subset
};

/**
 * @brief Symbolic region and information about classification uncertainty.
 *
 * @tparam Set Representation of the included symbolic states.
 *
 * states contains exactly the cells classified as contained.
 * It never contains outside_state.
 *
 * unresolved_cells counts ordinary cells whose classification was
 * unresolved. Cells classified as not_contained are not counted.
 *
 * @note A positive unresolved count means completeness was not
 *       established; it does not prove the result is strictly smaller
 *       than the exact whole-cell region.
 */
template<StateSet Set>
struct RegionSetResult {
    /** @brief Owned set of certified contained cells. */
    Set states;

    /** @brief Number of excluded cells with unresolved classification. */
    std::uint64_t unresolved_cells = 0;

    /**
     * @brief Whether every cell received a definite classification.
     *
     * When true, states equals the exact whole-cell region for the
     * configured partition and region semantics.
     */
    [[nodiscard]]
    bool is_exact() const noexcept {
        return unresolved_cells == 0;
    }
};

/**
 * @brief Constructs a symbolic region by classifying ordinary cells.
 *
 * @tparam Classifier A whole-cell region classifier whose Set supports
 *                    checked single-state membership updates.
 *
 * @param classifier Region classifier bound to the partition.
 * @param universe_reference Set identifying the output universe.
 * @param mode Treatment of unresolved classifications.
 * @return An owned symbolic region and uncertainty count, or an Error.
 *
 * The reference set's membership is ignored. An empty compatible
 * output set is created through universe_reference.make_empty().
 *
 * For every ordinary identifier in [1, ordinary_state_count()]:
 * - contained: insert the state into the output.
 * - not_contained: exclude the state.
 * - unresolved:
 *   - require_exact: return ErrorCode::numerical_failure.
 *   - certified_subset: exclude the state and increment the count.
 *
 * State zero is neither classified nor inserted.
 *
 * Exact result semantics:
 *
 *     states = {xi != 0 : X_xi is a subset of the concrete region}.
 *
 * In certified_subset mode with unresolved cells, states is a
 * certified subset of that exact whole-cell region.
 *
 * Validation:
 * - universe_reference must be compatible with classifier.
 * - Their ordinary state counts must agree.
 * - mode must be a supported enumerator.
 *
 * Reported validation errors:
 * - ErrorCode::incompatible_configuration for incompatible universes
 *   or differing state counts.
 * - ErrorCode::invalid_argument for an invalid mode value.
 *
 * Construction behavior:
 * - Create and reuse one classifier workspace.
 * - Examine every ordinary cell unless an error terminates the call.
 * - Check identifier-loop arithmetic to avoid overflow at the
 *   maximum representable identifier.
 * - Propagate allocation, classification, and set-operation errors.
 * - An invalid classification enumerator produces
 *   ErrorCode::internal_invariant_violation.
 * - No partial result is returned after an error.
 *
 * @pre The classifier's partition, region, numerical procedure,
 *      and boundary convention remain fixed throughout construction.
 *
 * @note Inputs are not modified or retained.
 * @note Empty output is a successful result when classification
 *       completes under the selected mode.
 * @note Errors should identify the cell whose classification or
 *       insertion failed.
 * @note Metadata must be retained when reporting synthesis results:
 *       maximality for an under-approximated specification does not
 *       establish maximality for the exact whole-cell specification.
 * @note Excluding unresolved cells is appropriate for constructing
 *       inner approximations of safe, target, or admissible regions.
 *       It must not be used blindly to construct forbidden regions
 *       whose complement will be treated as safe.
 * @note This scalar construction path requires Set::set().
 *       The foundational StateSet concept remains unchanged.
 * @note Symbolic backends may provide bulk construction separately.
 * @note Error construction and dependency operations may throw
 *       according to their documented contracts.
 */
template<StateRegionClassifier Classifier>
    requires requires(
        typename Classifier::Set& set,
        StateId state)
    {
        { set.set(state, true) } -> std::same_as<Result<void>>;
    }
[[nodiscard]]
Result<RegionSetResult<typename Classifier::Set>> build_region_set(
    const Classifier& classifier,
    const typename Classifier::Set& universe_reference,
    RegionSetMode mode = RegionSetMode::require_exact);

} // namespace symbolic

#include <symbolic/specifications/region_set.tpp>
