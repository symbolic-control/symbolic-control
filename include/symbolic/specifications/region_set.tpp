#pragma once

#include <string>
#include <utility>

#include <symbolic/specifications/region_set.hpp>

namespace symbolic {

template<StateRegionClassifier Classifier>
    requires requires(typename Classifier::Set& set, StateId state) {
        { set.set(state, true) } -> std::same_as<Result<void>>;
    }
Result<RegionSetResult<typename Classifier::Set>> build_region_set(
    const Classifier& classifier,
    const typename Classifier::Set& universe_reference,
    RegionSetMode mode)
{
    using Output = Result<RegionSetResult<typename Classifier::Set>>;
    constexpr auto operation = "build_region_set";
    const auto count = classifier.ordinary_state_count();
    if (universe_reference.ordinary_state_count() != count ||
        !classifier.compatible_with(universe_reference)) {
        return Output::failure({
            ErrorCode::incompatible_configuration, operation,
            "The reference set and region classifier must share a physical universe."
        });
    }
    if (mode != RegionSetMode::require_exact && mode != RegionSetMode::certified_subset) {
        return Output::failure({
            ErrorCode::invalid_argument, operation, "The region set mode is invalid."
        });
    }

    auto states = universe_reference.make_empty();
    if (!states) {
        return Output::failure(std::move(states).error());
    }
    auto workspace = classifier.make_workspace();
    if (!workspace) {
        auto error = std::move(workspace).error();
        error.message += " [build_region_set: creating classifier workspace]";
        return Output::failure(std::move(error));
    }

    std::uint64_t unresolved = 0;
    std::uint64_t id = 0;
    while (id < count) {
        const StateId state{++id};
        const auto failure = [id](Error error) {
            error.message += " [build_region_set: state " + std::to_string(id) + "]";
            return Output::failure(std::move(error));
        };

        auto classified = classifier.classify(state, workspace.value());
        if (!classified) {
            return failure(std::move(classified).error());
        }
        switch (classified.value()) {
        case RegionContainment::contained: {
            auto inserted = states.value().set(state, true);
            if (!inserted) {
                return failure(std::move(inserted).error());
            }
            break;
        }
        case RegionContainment::not_contained:
            break;
        case RegionContainment::unresolved:
            if (mode == RegionSetMode::require_exact) {
                return failure({
                    ErrorCode::numerical_failure, operation, "The cell's containment is unresolved."
                });
            }
            ++unresolved;
            break;
        default:
            return failure({
                ErrorCode::internal_invariant_violation, operation,
                "The classifier returned an invalid containment value."
            });
        }
    }

    return Output::success({std::move(states).value(), unresolved});
}

} // namespace symbolic
