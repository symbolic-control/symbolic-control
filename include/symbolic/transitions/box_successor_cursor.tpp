/**
 * @file box_successor_cursor.tpp
 * @brief Definitions of the BoxSuccessorCursor operations.
 *
 * Included at the end of box_successor_cursor.hpp. Do not compile this
 * file as a separate translation unit.
 */

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <new>
#include <optional>
#include <stdexcept>
#include <utility>

namespace symbolic {

namespace detail {

/** @brief Checks one axis against the AxisSuccessors invariants. */
[[nodiscard]]
inline bool valid_axis_successors(
    const AxisSuccessors& successors,
    const GridAxis& axis) noexcept
{
    if (successors.count > successors.intervals.size()) {
        return false;
    }

    for (std::size_t i = 0; i < successors.count; ++i) {
        const CellIndexInterval& interval = successors.intervals[i];

        if (interval.first > interval.last ||
            interval.last >= axis.subdivisions) {
            return false;
        }
    }

    if (successors.count == 2) {
        const CellIndex end = successors.intervals[0].last;
        const CellIndex start = successors.intervals[1].first;

        // Written as a difference: end + 1 could overflow.
        if (start <= end || start - end < 2) {
            return false;
        }
    }

    return true;
}

} // namespace detail

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
BoxSuccessorCursor<EnclosureProvider>::Workspace::Workspace(
    const BoxSuccessorCursor* owner,
    typename Transitions::Workspace transition_workspace)
    : owner_(owner),
      transition_workspace_(std::move(transition_workspace)) {}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
Result<typename BoxSuccessorCursor<EnclosureProvider>::Workspace>
BoxSuccessorCursor<EnclosureProvider>::make_workspace() const
{
    using Output = Result<Workspace>;

    const std::size_t dimension = transitions_->grid().dimension();

    try {
        auto transition_workspace = transitions_->make_workspace();

        if (!transition_workspace) {
            return Output::failure(
                std::move(transition_workspace).error());
        }

        Workspace workspace{
            this,
            std::move(transition_workspace).value()
        };

        workspace.axes_.resize(dimension);
        workspace.coordinates_.resize(dimension);
        workspace.interval_indices_.resize(dimension);

        return Output::success(std::move(workspace));
    } catch (const std::bad_alloc&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "BoxSuccessorCursor::make_workspace",
            "Unable to allocate cursor storage."
        });
    } catch (const std::length_error&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "BoxSuccessorCursor::make_workspace",
            "Cursor storage exceeds container capacity."
        });
    }
}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
Result<void> BoxSuccessorCursor<EnclosureProvider>::start(
    StateId state,
    CommandId command,
    Workspace& workspace) const
{
    const UniformGrid& grid = transitions_->grid();
    const std::size_t dimension = grid.dimension();

    // A moved-from workspace keeps its owner pointer but loses its buffers.
    if (workspace.owner_ != this || workspace.axes_.size() != dimension) {
        return Result<void>::failure({
            ErrorCode::incompatible_configuration,
            "BoxSuccessorCursor::start",
            "The workspace is moved-from or belongs to another cursor."
        });
    }

    workspace.query_valid_ = false;
    workspace.outside_pending_ = false;
    workspace.ordinary_pending_ = false;

    Result<BoxSuccessorsView> successors = transitions_->successors(
        state,
        command,
        workspace.transition_workspace_);

    if (!successors) {
        return Result<void>::failure(std::move(successors).error());
    }

    const BoxSuccessorsView& view = successors.value();

    bool well_formed =
        &view.grid == &grid && view.axes.size() == dimension;

    for (std::size_t i = 0; well_formed && i < dimension; ++i) {
        well_formed =
            detail::valid_axis_successors(view.axes[i], grid.axes()[i]);
    }

    if (!well_formed) {
        return Result<void>::failure({
            ErrorCode::internal_invariant_violation,
            "BoxSuccessorCursor::start",
            "The transition provider returned malformed axis ranges."
        });
    }

    std::copy(view.axes.begin(), view.axes.end(), workspace.axes_.begin());

    // Ordinary successors are a Cartesian product, so one empty axis
    // leaves none at all.
    bool ordinary = true;

    for (std::size_t i = 0; i < dimension; ++i) {
        const AxisSuccessors& axis = workspace.axes_[i];

        ordinary = ordinary && axis.count > 0;
        workspace.coordinates_[i] = axis.intervals[0].first;
        workspace.interval_indices_[i] = 0;
    }

    if (!ordinary && !view.includes_outside) {
        return Result<void>::failure({
            ErrorCode::internal_invariant_violation,
            "BoxSuccessorCursor::start",
            "The transition provider returned an empty successor set."
        });
    }

    workspace.outside_pending_ = view.includes_outside;
    workspace.ordinary_pending_ = ordinary;
    workspace.query_valid_ = true;

    return Result<void>::success();
}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
Result<std::optional<StateId>> BoxSuccessorCursor<EnclosureProvider>::next(
    Workspace& workspace) const
{
    using Output = Result<std::optional<StateId>>;

    const UniformGrid& grid = transitions_->grid();
    const std::size_t dimension = grid.dimension();

    if (workspace.owner_ != this || workspace.axes_.size() != dimension) {
        return Output::failure({
            ErrorCode::incompatible_configuration,
            "BoxSuccessorCursor::next",
            "The workspace is moved-from or belongs to another cursor."
        });
    }

    if (!workspace.query_valid_) {
        return Output::failure({
            ErrorCode::invalid_argument,
            "BoxSuccessorCursor::next",
            "No valid query is active; call start() first."
        });
    }

    if (workspace.outside_pending_) {
        workspace.outside_pending_ = false;
        return Output::success(outside_state);
    }

    if (!workspace.ordinary_pending_) {
        return Output::success(std::nullopt);
    }

    Result<StateId> encoded = grid.encode(workspace.coordinates_);

    if (!encoded) {
        workspace.query_valid_ = false;

        return Output::failure({
            ErrorCode::internal_invariant_violation,
            "BoxSuccessorCursor::next",
            "Cursor coordinates do not encode a valid state: " +
                encoded.error().message
        });
    }

    // Advance like an odometer with the first coordinate varying fastest,
    // treating each axis's sorted intervals as one sequence of digits.
    // Identifiers then come out in strictly increasing order.
    bool advanced = false;

    for (std::size_t i = 0; i < dimension && !advanced; ++i) {
        const AxisSuccessors& axis = workspace.axes_[i];
        CellIndex& coordinate = workspace.coordinates_[i];
        std::uint8_t& interval = workspace.interval_indices_[i];

        if (coordinate < axis.intervals[interval].last) {
            ++coordinate;
            advanced = true;
        } else if (interval + 1 < axis.count) {
            ++interval;
            coordinate = axis.intervals[interval].first;
            advanced = true;
        } else {
            interval = 0;
            coordinate = axis.intervals[0].first;
        }
    }

    workspace.ordinary_pending_ = advanced;

    return Output::success(encoded.value());
}

} // namespace symbolic
