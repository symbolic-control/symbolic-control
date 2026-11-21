#pragma once

#include <string>
#include <utility>

#include <symbolic/transitions/product_initialization.hpp>
#include <symbolic/transitions/product_provider.hpp>

namespace symbolic {

template<SuccessorProvider PhysicalProvider, CellLabeler Labeler, DeterministicTaskAutomaton Automaton>
ProductTransitionProvider<PhysicalProvider, Labeler, Automaton>::ProductTransitionProvider(
    const PhysicalTransitions& physical,
    const Labeler& labeler,
    const Automaton& automaton,
    ProductStateSpace encoding) noexcept
    : physical_(&physical),
      labeler_(&labeler),
      automaton_(&automaton),
      encoding_(std::move(encoding)) {}

template<SuccessorProvider PhysicalProvider, CellLabeler Labeler, DeterministicTaskAutomaton Automaton>
ProductTransitionProvider<PhysicalProvider, Labeler, Automaton>::Workspace::Workspace(
    const ProductTransitionProvider* owner,
    typename PhysicalTransitions::Workspace physical_workspace,
    typename Labeler::Workspace labeling_workspace)
    : owner_(owner),
      physical_workspace_(std::move(physical_workspace)),
      labeling_workspace_(std::move(labeling_workspace)) {}

template<SuccessorProvider PhysicalProvider, CellLabeler Labeler, DeterministicTaskAutomaton Automaton>
Result<ProductTransitionProvider<PhysicalProvider, Labeler, Automaton>>
ProductTransitionProvider<PhysicalProvider, Labeler, Automaton>::create(
    std::reference_wrapper<const PhysicalTransitions> physical,
    std::reference_wrapper<const Labeler> labeler,
    std::reference_wrapper<const Automaton> automaton,
    const PhysicalSet& physical_universe)
{
    using Output = Result<ProductTransitionProvider>;
    constexpr auto operation = "ProductTransitionProvider::create";
    const auto count = physical.get().ordinary_state_count();
    if (count != physical_universe.ordinary_state_count() ||
        count != labeler.get().ordinary_state_count() ||
        !labeler.get().compatible_with(physical_universe) ||
        physical.get().command_count() == 0 ||
        !detail::matching_label_alphabets(labeler.get().alphabet_size(), automaton.get().alphabet_size())) {
        return Output::failure({
            ErrorCode::incompatible_configuration, operation,
            "Physical counts, label alphabet and automaton must agree, with a positive command count."
        });
    }

    auto encoding = ProductStateSpace::create(count, automaton.get().state_count());
    if (!encoding) {
        return Output::failure(std::move(encoding).error());
    }
    return Output::success(ProductTransitionProvider{
        physical.get(), labeler.get(), automaton.get(), std::move(encoding).value()
    });
}

template<SuccessorProvider PhysicalProvider, CellLabeler Labeler, DeterministicTaskAutomaton Automaton>
auto ProductTransitionProvider<PhysicalProvider, Labeler, Automaton>::make_workspace() const
    -> Result<Workspace>
{
    using Output = Result<Workspace>;
    auto physical = physical_->make_workspace();
    if (!physical) {
        auto error = std::move(physical).error();
        error.message += " [ProductTransitionProvider::make_workspace: physical traversal]";
        return Output::failure(std::move(error));
    }

    auto labeling = labeler_->make_workspace();
    if (!labeling) {
        auto error = std::move(labeling).error();
        error.message += " [ProductTransitionProvider::make_workspace: labeling]";
        return Output::failure(std::move(error));
    }

    return Output::success(Workspace{
        this, std::move(physical).value(), std::move(labeling).value()
    });
}

template<SuccessorProvider PhysicalProvider, CellLabeler Labeler, DeterministicTaskAutomaton Automaton>
Result<void> ProductTransitionProvider<PhysicalProvider, Labeler, Automaton>::start(
    StateId state, CommandId command, Workspace& workspace) const
{
    constexpr auto operation = "ProductTransitionProvider::start";
    if (workspace.owner_ != this) {
        return Result<void>::failure({
            ErrorCode::incompatible_configuration, operation, "The workspace belongs to another provider."
        });
    }

    workspace.query_valid_ = false;
    workspace.exhausted_ = false;
    workspace.outside_pending_ = false;

    if (command.value == 0 || command.value > command_count()) {
        return Result<void>::failure({
            ErrorCode::invalid_identifier, operation, "The command is out of range."
        });
    }
    auto source = encoding_.decode(state);
    if (!source) {
        auto error = std::move(source).error();
        error.message += " [ProductTransitionProvider::start: product state " +
            std::to_string(state.value) + "]";
        return Result<void>::failure(std::move(error));
    }

    if (source.value()) {
        const auto [physical, memory] = *source.value();
        auto started = physical_->start(physical, command, workspace.physical_workspace_);
        if (!started) {
            auto error = std::move(started).error();
            error.message += " [ProductTransitionProvider::start: physical state " +
                std::to_string(physical.value) + ", command " + std::to_string(command.value) + "]";
            return Result<void>::failure(std::move(error));
        }
        workspace.source_memory_ = memory;
    } else {
        workspace.outside_pending_ = true;
    }
    workspace.query_valid_ = true;
    return Result<void>::success();
}

template<SuccessorProvider PhysicalProvider, CellLabeler Labeler, DeterministicTaskAutomaton Automaton>
Result<std::optional<StateId>>
ProductTransitionProvider<PhysicalProvider, Labeler, Automaton>::next(Workspace& workspace) const
{
    using Output = Result<std::optional<StateId>>;
    constexpr auto operation = "ProductTransitionProvider::next";
    if (workspace.owner_ != this) {
        return Output::failure({
            ErrorCode::incompatible_configuration, operation, "The workspace belongs to another provider."
        });
    }
    if (!workspace.query_valid_) {
        return Output::failure({
            ErrorCode::invalid_argument, operation, "Start a successful traversal before calling next()."
        });
    }
    if (workspace.exhausted_) {
        return Output::success(std::nullopt);
    }
    if (workspace.outside_pending_) {
        workspace.outside_pending_ = false;
        workspace.exhausted_ = true;
        return Output::success(outside_state);
    }

    // A dependency failure may have partially advanced the physical cursor.
    workspace.query_valid_ = false;
    auto next = physical_->next(workspace.physical_workspace_);
    if (!next) {
        auto error = std::move(next).error();
        error.message += " [ProductTransitionProvider::next: physical traversal]";
        return Output::failure(std::move(error));
    }
    if (!next.value()) {
        workspace.exhausted_ = true;
        workspace.query_valid_ = true;
        return Output::success(std::nullopt);
    }

    const auto physical = *next.value();
    if (physical == outside_state) {
        workspace.query_valid_ = true;
        return Output::success(outside_state);
    }
    if (physical.value > encoding_.physical_state_count()) {
        return Output::failure(detail::with_physical_state_context({
            ErrorCode::internal_invariant_violation, operation,
            "The physical provider returned an out-of-range successor."
        }, operation, physical));
    }

    auto memory = detail::consume_cell_label(
        physical, workspace.source_memory_, *labeler_, *automaton_, workspace.labeling_workspace_, operation);
    if (!memory) {
        return Output::failure(std::move(memory).error());
    }
    auto encoded = encoding_.encode({physical, memory.value()});
    if (!encoded) {
        return Output::failure(std::move(encoded).error());
    }

    workspace.query_valid_ = true;
    return Output::success(encoded.value());
}

} // namespace symbolic
