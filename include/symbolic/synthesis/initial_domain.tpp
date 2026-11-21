#pragma once

#include <utility>

#include <symbolic/sets/detail/visit_ordinary_members.hpp>
#include <symbolic/synthesis/initial_domain.hpp>

namespace symbolic {

template<CellLabeler Labeler, DeterministicTaskAutomaton Automaton, StateSet ProductSet>
    requires requires(typename Labeler::Set& set, StateId state) {
        { set.set(state, true) } -> std::same_as<Result<void>>;
    }
Result<typename Labeler::Set> compute_initial_domain(
    const ProductStateSpace& encoding,
    const Labeler& labeler,
    const Automaton& automaton,
    const typename Labeler::Set& physical_admissible,
    const ProductSet& product_winning)
{
    using Output = Result<typename Labeler::Set>;
    constexpr auto operation = "compute_initial_domain";
    if (!detail::matching_product_labeling(encoding, labeler, automaton) ||
        physical_admissible.ordinary_state_count() != encoding.physical_state_count() ||
        product_winning.ordinary_state_count() != encoding.ordinary_state_count() ||
        !labeler.compatible_with(physical_admissible)) {
        return Output::failure({
            ErrorCode::incompatible_configuration, operation,
            "The physical and product domains, labeler and automaton must match the encoding."
        });
    }
    if constexpr (std::same_as<typename Labeler::Set, ProductSet>) {
        if (physical_admissible.compatible_with(product_winning)) {
            return Output::failure({
                ErrorCode::incompatible_configuration, operation,
                "The physical and product domains must use distinct universes."
            });
        }
    }

    auto physical_outside = physical_admissible.contains(outside_state);
    if (!physical_outside) {
        return Output::failure(std::move(physical_outside).error());
    }
    auto product_outside = product_winning.contains(outside_state);
    if (!product_outside) {
        return Output::failure(std::move(product_outside).error());
    }
    if (physical_outside.value() || product_outside.value()) {
        return Output::failure({
            ErrorCode::invalid_argument, operation, "The input domains must exclude state zero."
        });
    }

    auto domain = physical_admissible.make_empty();
    if (!domain) {
        return domain;
    }
    auto workspace = labeler.make_workspace();
    if (!workspace) {
        auto error = std::move(workspace).error();
        error.message += " [compute_initial_domain: creating labeler workspace]";
        return Output::failure(std::move(error));
    }

    auto built = detail::visit_ordinary_members(physical_admissible,
        [&](StateId physical) -> Result<void> {
            const auto failure = [physical](Error error) {
                return Result<void>::failure(detail::with_physical_state_context(
                    std::move(error), "compute_initial_domain", physical));
            };
            auto initial = initialize_product_state(physical, encoding, labeler, automaton, workspace.value());
            if (!initial) {
                return failure(std::move(initial).error());
            }
            auto winning = product_winning.contains(initial.value());
            if (!winning) {
                return failure(std::move(winning).error());
            }
            if (winning.value()) {
                auto included = domain.value().set(physical, true);
                if (!included) {
                    return failure(std::move(included).error());
                }
            }
            return Result<void>::success();
        });
    if (!built) {
        return Output::failure(std::move(built).error());
    }
    return domain;
}

} // namespace symbolic
