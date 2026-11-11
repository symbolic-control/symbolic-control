/**
 * @file labeling.hpp
 * @brief Certified cell labeling for automaton-based specifications.
 */

#pragma once

#include <concepts>
#include <cstdint>
#include <variant>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/state_set.hpp>

namespace symbolic {

/**
 * @brief Identifier of a symbol in a task's finite label alphabet.
 *
 * Valid values are in [0, alphabet_size()).
 * Zero is a valid label and has no reserved semantic meaning.
 *
 * A label may encode a region category or an entire valuation of
 * atomic propositions. Its interpretation belongs to the task.
 *
 * @note This wrapper does not validate the identifier.
 */
struct LabelId {
    std::uint32_t value;

    bool operator==(const LabelId&) const = default;
};

/**
 * @brief Certifies that every point in an owned cell has this label.
 */
struct UniformCellLabel {
    LabelId label;
};

/**
 * @brief Certifies that an owned cell contains different labels.
 *
 * No single label correctly represents the entire cell under
 * the current partition and boundary-ownership convention.
 */
struct NonuniformCellLabel {};

/**
 * @brief Reports that label uniformity could not be determined.
 *
 * Neither uniformity nor nonuniformity has been certified.
 */
struct UnresolvedCellLabel {};

/**
 * @brief Successful outcome of a cell-label classification.
 *
 * Computational failures are returned separately through Result.
 * Default construction represents unresolved classification.
 */
using CellLabelResult = std::variant<
    UnresolvedCellLabel,
    UniformCellLabel,
    NonuniformCellLabel>;

/**
 * @brief Requirements for certified labeling of ordinary symbolic cells.
 *
 * A labeler binds:
 * - A concrete labeling function.
 * - A finite label alphabet and its interpretation.
 * - A partition, state encoding, and boundary-ownership convention.
 * - A numerical classification procedure.
 *
 * Required associated types:
 * - Set: state-set type used for universe compatibility.
 * - Workspace: move-constructible reusable temporary storage.
 *
 * Required operations:
 * - ordinary_state_count(): maximum ordinary state identifier.
 * - alphabet_size(): number of labels.
 * - compatible_with(set): compatibility with the bound state universe.
 * - make_workspace(): creates compatible temporary storage.
 * - classify(state, workspace): classifies the cell's label uniformity.
 *
 * Label semantics:
 * - UniformCellLabel certifies that every point in the actual owned
 *   cell has the returned label.
 * - NonuniformCellLabel certifies that at least two points in that
 *   cell have different labels.
 * - UnresolvedCellLabel reports inability to certify either outcome.
 *
 * Alphabet requirements:
 * - alphabet_size() is positive.
 * - Every returned LabelId is smaller than alphabet_size().
 * - Alphabet size is at most 2^32, matching LabelId's range.
 * - The interpretation of every label remains fixed.
 *
 * Geometry requirements:
 * - Classification uses actual quantizer boundary ownership.
 * - Testing only a cell center does not establish uniformity.
 * - A closed-cell enclosure may help prove uniformity, but labels
 *   on points not owned by the cell do not establish nonuniformity.
 * - Periodic coordinates follow the partition's convention.
 *
 * Compatibility:
 * - Equal state counts alone do not establish universe compatibility.
 * - Equal alphabet sizes alone do not establish compatibility with
 *   an automaton: the meanings and encodings of labels must agree.
 * - The application establishes these associations during setup.
 *
 * Validation and errors:
 * - Valid query identifiers are in [1, ordinary_state_count()].
 * - State zero and out-of-range states produce
 *   ErrorCode::invalid_identifier.
 * - Detected workspace mismatches produce
 *   ErrorCode::incompatible_configuration.
 * - Invalid configuration and backend failures produce Error.
 * - Expected classification uncertainty produces UnresolvedCellLabel.
 *
 * Workspace:
 * - make_workspace() may allocate.
 * - Workspace is compatible with the labeler that created it.
 * - Concurrent calls require independent workspace.
 * - Workspace contents are unspecified after failure.
 *
 * @note A deterministic automaton-product construction requires a
 *       certified uniform label for every ordinary cell it uses.
 *       Nonuniform or unresolved results must not be replaced by
 *       an arbitrary label or treated as missing transitions.
 * @note Resolving nonuniformity must preserve the competition's
 *       partition constraints and the declared labeling semantics.
 * @note Outside-state rejection is handled by the product/runtime
 *       layer rather than by inventing a concrete label for state zero.
 * @note Classification is deterministic for a fixed configuration.
 * @note Implementations document ownership, allocation, and
 *       thread-safety guarantees.
 * @note This concept checks signatures, not labeling correctness.
 */
template<class Labeler>
concept CellLabeler =
    requires {
        typename Labeler::Set;
        typename Labeler::Workspace;

        requires StateSet<typename Labeler::Set>;
        requires std::move_constructible<typename Labeler::Workspace>;
    }
    && requires(
        const Labeler& labeler,
        const typename Labeler::Set& set,
        StateId state,
        typename Labeler::Workspace& workspace)
{
    { labeler.ordinary_state_count() }
        noexcept -> std::same_as<std::uint64_t>;

    { labeler.alphabet_size() }
        noexcept -> std::same_as<std::uint64_t>;

    { labeler.compatible_with(set) }
        noexcept -> std::same_as<bool>;

    { labeler.make_workspace() }
        -> std::same_as<Result<typename Labeler::Workspace>>;

    { labeler.classify(state, workspace) }
        -> std::same_as<Result<CellLabelResult>>;
};

} // namespace symbolic