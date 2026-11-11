/**
 * @file state_region.hpp
 * @brief Certified whole-cell classification against a concrete region.
 */

#pragma once

#include <concepts>
#include <cstdint>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/state_set.hpp>

namespace symbolic {

/**
 * @brief Result of testing whether an owned cell lies inside a region.
 *
 * Classifications concern the actual cell defined by the quantizer,
 * including its boundary-ownership convention.
 */
enum class RegionContainment {
    /**
     * Every concrete state belonging to the cell satisfies the region
     * specification.
     */
    contained,

    /**
     * At least one concrete state belonging to the cell lies outside
     * the region.
     *
     * This does not imply that the entire cell lies outside.
     */
    not_contained,

    /**
     * Neither containment nor non-containment has been certified.
     *
     * Must not be interpreted as either of the other classifications.
     */
    unresolved
};

/**
 * @brief Requirements for whole-cell classification against a region.
 *
 * A classifier binds:
 * - A concrete region S.
 * - A state partition and identifier encoding.
 * - Its quantization and boundary-ownership convention.
 * - The numerical procedure used to certify classification.
 *
 * For an ordinary state xi, let X_xi denote its actual owned cell.
 * classify() determines whether:
 *
 *     X_xi is a subset of S.
 *
 * Required associated types:
 * - Set: a type satisfying StateSet, used for universe compatibility.
 * - Workspace: move-constructible reusable temporary storage.
 *
 * Required operations:
 * - ordinary_state_count(): maximum ordinary state identifier.
 * - compatible_with(set): whether the set uses the bound universe.
 * - make_workspace(): creates compatible temporary storage.
 * - classify(state, workspace): classifies an ordinary cell.
 *
 * Classification contract:
 * - contained certifies that every point in X_xi belongs to S.
 * - not_contained certifies that some point in X_xi lies outside S.
 * - unresolved means the procedure cannot certify either conclusion.
 *
 * A region may be open, closed, or otherwise specified. Its boundary
 * semantics must be explicit in the concrete implementation.
 *
 * Boundary and geometry requirements:
 * - Classification concerns owned cells, not merely cell centers.
 * - A conservative box enclosing the entire owned cell may be used
 *   to prove containment if that entire box lies inside S.
 * - Failure of that box to lie inside S does not by itself prove
 *   non-containment of the owned cell.
 * - A counterexample must belong to the owned cell, not merely to
 *   a neighboring cell's boundary or a numerical enclosure margin.
 * - Periodic coordinates must use the same interpretation as the
 *   bound partition and quantizer.
 *
 * Universe compatibility:
 * - compatible_with() checks the bound state-set universe.
 * - Equal state counts alone do not establish compatibility.
 * - The association between universe, partition, and quantization
 *   convention is established during concrete-classifier setup.
 * - Different region classifiers may share the same universe.
 *
 * Workspace contract:
 * - make_workspace() may allocate.
 * - Workspace is compatible with the classifier that created it.
 * - Compatibility with other classifier instances is not assumed.
 * - Concurrent calls require independent workspace.
 * - Workspace contents are unspecified after failure.
 *
 * Query validation:
 * - Valid identifiers are in [1, ordinary_state_count()].
 * - State zero is rejected with ErrorCode::invalid_identifier.
 * - Identifiers above ordinary_state_count() are also rejected.
 * - Detected workspace mismatches produce
 *   ErrorCode::incompatible_configuration.
 *
 * Failure semantics:
 * - Expected numerical or geometric uncertainty produces unresolved.
 * - Invalid configuration, allocation failure, or backend failure
 *   produces Error.
 * - A failed computation must not be disguised as unresolved.
 * - No classification may be fabricated from an unsuccessful result.
 *
 * Configuration must remain fixed during symbolic-set construction.
 * Classification must be deterministic for a fixed configuration
 * and state; workspace reuse must not change its meaning.
 *
 * @note This concept checks signatures, not mathematical correctness.
 * @note The classifier does not construct or modify symbolic sets.
 * @note Handling unresolved cells belongs to the set-construction
 *       operation and its declared exact or conservative mode.
 * @note The framework's safe, target, and admissible sets exclude
 *       outside_state; this interface does not classify its geometry.
 * @note Implementations document ownership, allocation guarantees,
 *       and thread-safety requirements.
 * @note Error construction may allocate and throw.
 */
template<class Classifier>
concept StateRegionClassifier =
    requires {
        typename Classifier::Set;
        typename Classifier::Workspace;

        requires StateSet<typename Classifier::Set>;
        requires std::move_constructible<
            typename Classifier::Workspace>;
    }
    && requires(
        const Classifier& classifier,
        const typename Classifier::Set& set,
        StateId state,
        typename Classifier::Workspace& workspace)
{
    { classifier.ordinary_state_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { classifier.compatible_with(set) }
        noexcept -> std::same_as<bool>;

    { classifier.make_workspace() }
        -> std::same_as<Result<typename Classifier::Workspace>>;

    { classifier.classify(state, workspace) }
        -> std::same_as<Result<RegionContainment>>;
};

} 