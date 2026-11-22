/**
 * @file on_demand.tpp
 * @brief Definitions of the OnDemandTransitions operations.
 *
 * Included at the end of on_demand.hpp. Do not compile this file
 * as a separate translation unit.
 */

#pragma once

#include <symbolic/transitions/on_demand.hpp>

#include <algorithm>
#include <cstddef>
#include <functional>
#include <limits>
#include <new>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <symbolic/core/certified_numerics.hpp>

namespace symbolic {

namespace detail {

/**
 * @brief Adds the failing transition and stage to an underlying error.
 *
 * Keeps the original error code, operation, and message, so the cause
 * remains available to callers and readers.
 *
 * @note Runs only on failure, so it may allocate.
 */
[[nodiscard]]
inline Error with_transition_context(
    Error cause,
    const char* stage,
    StateId state,
    CommandId command)
{
    return Error{
        cause.code,
        "OnDemandTransitions::successors",
        "State " + std::to_string(state.value) +
            ", command " + std::to_string(command.value) +
            ", " + stage + ": " + cause.operation +
            ": " + cause.message
    };
}

} // namespace detail

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
OnDemandTransitions<EnclosureProvider>::Workspace::Workspace(
    const UniformGrid* grid,
    const CartesianCommandSet* commands,
    const EnclosureProvider* enclosure,
    typename EnclosureProvider::Workspace enclosure_workspace)
    : grid_(grid),
      commands_(commands),
      enclosure_(enclosure),
      enclosure_workspace_(std::move(enclosure_workspace)) {}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
OnDemandTransitions<EnclosureProvider>::OnDemandTransitions(
    const UniformGrid& grid,
    const CartesianCommandSet& commands,
    const EnclosureProvider& enclosure,
    std::vector<Real> disturbance_lower,
    std::vector<Real> disturbance_upper,
    std::shared_ptr<const std::size_t> cache_configuration)
    : grid_(&grid),
      commands_(&commands),
      enclosure_(&enclosure),
      disturbance_lower_(std::move(disturbance_lower)),
      disturbance_upper_(std::move(disturbance_upper)),
      cache_configuration_(std::move(cache_configuration)) {}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
Result<OnDemandTransitions<EnclosureProvider>>
OnDemandTransitions<EnclosureProvider>::create(
    std::reference_wrapper<const UniformGrid> grid,
    std::reference_wrapper<const CartesianCommandSet> commands,
    std::reference_wrapper<const EnclosureProvider> enclosure,
    BoxView disturbance_box)
{
    return create(grid, commands, enclosure, disturbance_box, 0);
}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
Result<OnDemandTransitions<EnclosureProvider>>
OnDemandTransitions<EnclosureProvider>::create(
    std::reference_wrapper<const UniformGrid> grid,
    std::reference_wrapper<const CartesianCommandSet> commands,
    std::reference_wrapper<const EnclosureProvider> enclosure,
    BoxView disturbance_box,
    std::size_t max_cache_bytes)
{
    using Output = Result<OnDemandTransitions>;

    const std::size_t disturbance_size =
        enclosure.get().disturbance_dimension();

    if (grid.get().dimension() != enclosure.get().state_dimension() ||
        commands.get().dimension() != enclosure.get().command_dimension() ||
        disturbance_box.lower.size() != disturbance_size ||
        disturbance_box.upper.size() != disturbance_size) {
        return Output::failure({
            ErrorCode::dimension_mismatch,
            "OnDemandTransitions::create",
            "The grid, commands, disturbance box, and enclosure disagree."
        });
    }

    if (!has_gradual_underflow()) {
        return Output::failure({
            ErrorCode::numerical_failure,
            "OnDemandTransitions::create",
            "Certified arithmetic requires gradual underflow."
        });
    }

    if (!all_finite(disturbance_box.lower) ||
        !all_finite(disturbance_box.upper)) {
        return Output::failure({
            ErrorCode::invalid_argument,
            "OnDemandTransitions::create",
            "Disturbance bounds must be finite."
        });
    }

    if (!bounds_ordered(disturbance_box.lower, disturbance_box.upper)) {
        return Output::failure({
            ErrorCode::invalid_bounds,
            "OnDemandTransitions::create",
            "Every lower bound must not exceed its upper bound."
        });
    }

    try {
        return Output::success(OnDemandTransitions{
            grid.get(),
            commands.get(),
            enclosure.get(),
            std::vector<Real>(
                disturbance_box.lower.begin(),
                disturbance_box.lower.end()),
            std::vector<Real>(
                disturbance_box.upper.begin(),
                disturbance_box.upper.end()),
            max_cache_bytes == 0 ? nullptr
                : std::make_shared<const std::size_t>(max_cache_bytes)
        });
    } catch (const std::bad_alloc&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "OnDemandTransitions::create",
            "Unable to allocate the transition configuration."
        });
    } catch (const std::length_error&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "OnDemandTransitions::create",
            "The disturbance bounds exceed container capacity."
        });
    }
}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
Result<typename OnDemandTransitions<EnclosureProvider>::Workspace>
OnDemandTransitions<EnclosureProvider>::make_workspace() const
{
    using Output = Result<Workspace>;

    const std::size_t state_size = grid_->dimension();

    try {
        auto enclosure_workspace = enclosure_->make_workspace();

        if (!enclosure_workspace) {
            return Output::failure(
                std::move(enclosure_workspace).error());
        }

        Workspace workspace{
            grid_,
            commands_,
            enclosure_,
            std::move(enclosure_workspace).value()
        };

        workspace.cell_lower_.resize(state_size);
        workspace.cell_upper_.resize(state_size);
        workspace.command_.resize(commands_->dimension());
        workspace.reachable_lower_.resize(state_size);
        workspace.reachable_upper_.resize(state_size);
        workspace.successor_axes_.resize(state_size);

        using CacheEntry = typename Workspace::CacheEntry;
        constexpr auto max_size = std::numeric_limits<std::size_t>::max();
        if (cache_configuration_ &&
            state_size <= (max_size - sizeof(CacheEntry)) / sizeof(AxisSuccessors)) {
            const auto bytes_per_slot = sizeof(CacheEntry) + state_size * sizeof(AxisSuccessors);
            auto slots = std::min({
                *cache_configuration_ / bytes_per_slot,
                workspace.cache_entries_.max_size(),
                workspace.cache_axes_.max_size() / state_size
            });
            if (cell_count() <= slots / command_count()) {
                slots = static_cast<std::size_t>(cell_count() * command_count());
            }
            workspace.cache_entries_.resize(slots);
            workspace.cache_axes_.resize(slots * state_size);
            workspace.cache_configuration_ = cache_configuration_;
        }

        return Output::success(std::move(workspace));
    } catch (const std::bad_alloc&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "OnDemandTransitions::make_workspace",
            "Unable to allocate transition storage."
        });
    } catch (const std::length_error&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "OnDemandTransitions::make_workspace",
            "Transition storage exceeds container capacity."
        });
    }
}

template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
Result<BoxSuccessorsView> OnDemandTransitions<EnclosureProvider>::successors(
    StateId state,
    CommandId command,
    Workspace& workspace) const
{
    using Output = Result<BoxSuccessorsView>;

    // A moved-from workspace keeps its pointers but loses its buffers.
    if (workspace.grid_ != grid_ ||
        workspace.commands_ != commands_ ||
        workspace.enclosure_ != enclosure_ ||
        workspace.successor_axes_.size() != grid_->dimension()) {
        return Output::failure({
            ErrorCode::incompatible_configuration,
            "OnDemandTransitions::successors",
            "The workspace is moved-from or has different dependencies."
        });
    }

    if (state.value > cell_count() ||
        command.value == 0 ||
        command.value > command_count()) {
        return Output::failure({
            ErrorCode::invalid_identifier,
            "OnDemandTransitions::successors",
            "State " + std::to_string(state.value) +
                " or command " + std::to_string(command.value) +
                " is out of range."
        });
    }

    if (state == outside_state) {
        for (AxisSuccessors& axis : workspace.successor_axes_) {
            axis = AxisSuccessors{};
        }

        return Output::success(BoxSuccessorsView{
            *grid_,
            workspace.successor_axes_,
            true
        });
    }

    const MutableBoxView cell{workspace.cell_lower_, workspace.cell_upper_};

    if (!has_gradual_underflow()) {
        return Output::failure({
            ErrorCode::numerical_failure,
            "OnDemandTransitions::successors",
            "Certified arithmetic requires gradual underflow."
        });
    }

    const auto rounding = detail::rounding_configuration();
    typename Workspace::CacheEntry* entry = nullptr;
    std::span<AxisSuccessors> cached_axes;
    if (!workspace.cache_entries_.empty() &&
        workspace.cache_configuration_ == cache_configuration_ && rounding.first >= 0) {
        if (workspace.cache_rounding_ != rounding) {
            std::ranges::fill(workspace.cache_entries_, typename Workspace::CacheEntry{});
            workspace.cache_rounding_ = rounding;
        }

        // Unsigned overflow is harmless for slot selection. Full IDs are
        // checked on hits, including when several pairs use the same slot.
        const auto key = (state.value - 1) * command_count() + command.value - 1;
        const auto slot = static_cast<std::size_t>(key % workspace.cache_entries_.size());
        entry = &workspace.cache_entries_[slot];
        const auto dimensions = grid_->dimension();
        cached_axes = std::span<AxisSuccessors>{workspace.cache_axes_}.subspan(
            slot * dimensions, dimensions);
        if (entry->state == state && entry->command == command) {
            ++workspace.cache_hits_;
            return Output::success(BoxSuccessorsView{*grid_, cached_axes, entry->includes_outside});
        }
        ++workspace.cache_misses_;
    }
    if (workspace.cached_cell_ != state ||
        rounding.first < 0 || workspace.cached_cell_rounding_ != rounding) {
        // A failed write may have modified the buffer.
        workspace.cached_cell_ = outside_state;
        auto bounds = grid_->cell_bounds(state, cell);
        if (!bounds) {
            return Output::failure(detail::with_transition_context(
                std::move(bounds).error(), "cell bounds", state, command));
        }
        workspace.cached_cell_ = state;
        workspace.cached_cell_rounding_ = rounding;
    }

    // Command coordinates are copied exactly from the immutable command set.
    if (workspace.cached_command_ != command) {
        workspace.cached_command_ = CommandId{0};
        auto decoded = commands_->command(command, workspace.command_);
        if (!decoded) {
            return Output::failure(detail::with_transition_context(
                std::move(decoded).error(), "command decoding", state, command));
        }
        workspace.cached_command_ = command;
    }

    const MutableBoxView reachable{
        workspace.reachable_lower_,
        workspace.reachable_upper_
    };

    Result<void> enclosed = enclosure_->enclose(
        cell.as_const(),
        workspace.command_,
        BoxView{disturbance_lower_, disturbance_upper_},
        reachable,
        workspace.enclosure_workspace_);

    if (!enclosed) {
        return Output::failure(detail::with_transition_context(
            std::move(enclosed).error(), "enclosure", state, command));
    }

    Result<BoxSuccessorsView> mapped = BoxSuccessorMapper(*grid_).map(
        reachable.as_const(),
        workspace.successor_axes_);

    if (!mapped) {
        return Output::failure(detail::with_transition_context(
            std::move(mapped).error(), "successor mapping", state, command));
    }

    if (entry != nullptr) {
        const auto& view = mapped.value();
        std::ranges::copy(view.axes, cached_axes.begin());
        *entry = {state, command, view.includes_outside};
    }
    return mapped;
}

} // namespace symbolic
