/**
 * @file box_successor_cursor.tpp
 * @brief Definitions of the BoxSuccessorCursor operations.
 *
 * Included at the end of box_successor_cursor.hpp. Do not compile this
 * file as a separate translation unit.
 */

#pragma once

#include <symbolic/transitions/box_successor_cursor.hpp>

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

        workspace.coordinates_.resize(dimension);
        workspace.interval_indices_.resize(dimension);
        workspace.strides_.resize(dimension);

        std::uint64_t stride = 1;
        const auto grid_axes = transitions_->grid().axes();
        for (std::size_t i = 0; i < dimension; ++i) {
            workspace.strides_[i] = stride;
            // Grid construction has checked the entire positive product.
            stride *= grid_axes[i].subdivisions;
        }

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
    auto result = prepare_query<true>(state, command, workspace);
    if (!result) {
        return Result<void>::failure(std::move(result).error());
    }
    return Result<void>::success();
}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<typename EnclosureProvider::Workspace>
template<bool BeginTraversal>
Result<bool> BoxSuccessorCursor<EnclosureProvider>::prepare_query(
    StateId state, CommandId command, Workspace& workspace) const
{
    constexpr auto operation = BeginTraversal ? "BoxSuccessorCursor::start"
                                               : "BoxSuccessorCursor::nonempty_within_ordinary_grid";
    const UniformGrid& grid = transitions_->grid();
    const std::size_t dimension = grid.dimension();

    // A moved-from workspace keeps its owner pointer but loses its buffers.
    if (workspace.owner_ != this || workspace.coordinates_.size() != dimension) {
        return Result<bool>::failure({
            ErrorCode::incompatible_configuration,
            operation,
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
        return Result<bool>::failure(std::move(successors).error());
    }

    const BoxSuccessorsView& view = successors.value();

    const auto malformed_ranges = [operation] {
        return Result<bool>::failure({
            ErrorCode::internal_invariant_violation,
            operation,
            "The transition provider returned malformed axis ranges."
        });
    };
    if (&view.grid != &grid || view.axes.size() != dimension) {
        return malformed_ranges();
    }

    bool ordinary = true;
    StateId first{1};
    const auto grid_axes = grid.axes();

    for (std::size_t i = 0; i < dimension; ++i) {
        const AxisSuccessors& axis = view.axes[i];
        if (!detail::valid_axis_successors(axis, grid_axes[i])) {
            return malformed_ranges();
        }

        ordinary = ordinary && axis.count != 0;
        if constexpr (BeginTraversal) {
            const CellIndex coordinate = axis.count == 0 ? 0 : axis.intervals[0].first;
            workspace.coordinates_[i] = coordinate;
            workspace.interval_indices_[i] = 0;
            first.value += static_cast<std::uint64_t>(coordinate) * workspace.strides_[i];
        }
    }

    if (!ordinary && !view.includes_outside) {
        return Result<bool>::failure({
            ErrorCode::internal_invariant_violation,
            operation,
            "The transition provider returned an empty successor set."
        });
    }

    if constexpr (BeginTraversal) {
        workspace.axes_ = view.axes;
        workspace.next_state_ = first;
        workspace.outside_pending_ = view.includes_outside;
        workspace.ordinary_pending_ = ordinary;
        workspace.query_valid_ = true;
    }
    return Result<bool>::success(ordinary && !view.includes_outside);
}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
Result<std::optional<StateId>> BoxSuccessorCursor<EnclosureProvider>::next(
    Workspace& workspace) const
{
    return take_next<false>(workspace);
}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
Result<std::optional<SuccessorRange>>
BoxSuccessorCursor<EnclosureProvider>::next_range(Workspace& workspace) const
{
    return take_next<true>(workspace);
}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
template<bool WholeRun>
auto BoxSuccessorCursor<EnclosureProvider>::take_next(
    Workspace& workspace) const -> Result<std::optional<Step<WholeRun>>>
{
    using Output = Result<std::optional<Step<WholeRun>>>;
    constexpr auto operation = WholeRun
        ? "BoxSuccessorCursor::next_range"
        : "BoxSuccessorCursor::next";

    const UniformGrid& grid = transitions_->grid();
    const std::size_t dimension = grid.dimension();

    if (workspace.owner_ != this || workspace.coordinates_.size() != dimension) {
        return Output::failure({
            ErrorCode::incompatible_configuration,
            operation,
            "The workspace is moved-from or belongs to another cursor."
        });
    }

    if (!workspace.query_valid_) {
        return Output::failure({
            ErrorCode::invalid_argument,
            operation,
            "No valid query is active; call start() first."
        });
    }

    if (workspace.outside_pending_) {
        workspace.outside_pending_ = false;
        if constexpr (WholeRun) {
            return Output::success(SuccessorRange{outside_state, outside_state});
        } else {
            return Output::success(outside_state);
        }
    }

    if (!workspace.ordinary_pending_) {
        return Output::success(std::nullopt);
    }

    const StateId first = workspace.next_state_;
    const Step<WholeRun> result = [&] {
        if constexpr (WholeRun) {
            CellIndex& coordinate = workspace.coordinates_[0];
            const auto interval = workspace.interval_indices_[0];
            const CellIndex last = workspace.axes_[0].intervals[interval].last;
            // Axis zero has stride one. Jump to the last ID of this run.
            workspace.next_state_.value += last - coordinate;
            coordinate = last;
            return SuccessorRange{first, workspace.next_state_};
        } else {
            return first;
        }
    }();
    // Change one coordinate at a time. Each intermediate identifier is a
    // valid mixed-radix combination of in-range coordinates.
    for (std::size_t i = 0; i < dimension; ++i) {
        const AxisSuccessors& axis = workspace.axes_[i];
        CellIndex& coordinate = workspace.coordinates_[i];
        std::uint8_t& interval = workspace.interval_indices_[i];
        const std::uint64_t stride = workspace.strides_[i];

        if (coordinate < axis.intervals[interval].last) {
            ++coordinate;
            workspace.next_state_.value += stride;
            return Output::success(result);
        }

        const CellIndex previous = coordinate;
        if (interval + 1 < axis.count) {
            ++interval;
            coordinate = axis.intervals[interval].first;
            workspace.next_state_.value += static_cast<std::uint64_t>(coordinate - previous) * stride;
            return Output::success(result);
        }

        interval = 0;
        coordinate = axis.intervals[0].first;
        workspace.next_state_.value -= static_cast<std::uint64_t>(previous - coordinate) * stride;
    }

    workspace.ordinary_pending_ = false;
    return Output::success(result);
}

} // namespace symbolic
