#pragma once

#include <concepts>
#include <cstdint>
#include <string>
#include <utility>

#include <symbolic/sets/detail/packed_state_set_word_writer.hpp>
#include <symbolic/sets/detail/visit_ordinary_members.hpp>
#include <symbolic/specifications/product_specification.hpp>

namespace symbolic {

template<
    DeterministicTaskAutomaton Automaton,
    StateSet PhysicalSet,
    StateSet ProductSet>
    requires requires(ProductSet& set, StateId state) {
        { set.set(state, true) } -> std::same_as<Result<void>>;
    }
Result<ProductSpecification<ProductSet>> make_product_specification(
    const ProductStateSpace& encoding,
    const Automaton& automaton,
    const PhysicalSet& physical_admissible,
    const ProductSet& product_universe)
{
    using Output = Result<ProductSpecification<ProductSet>>;
    constexpr auto operation = "make_product_specification";

    if (physical_admissible.ordinary_state_count() != encoding.physical_state_count() ||
        automaton.state_count() != encoding.automaton_state_count() ||
        product_universe.ordinary_state_count() != encoding.ordinary_state_count()) {
        return Output::failure({
            ErrorCode::dimension_mismatch, operation,
            "The physical set, product set and automaton counts must match the encoding."
        });
    }
    if constexpr (std::same_as<PhysicalSet, ProductSet>) {
        if (physical_admissible.compatible_with(product_universe)) {
            return Output::failure({
                ErrorCode::incompatible_configuration, operation,
                "The physical and product sets must use distinct universes."
            });
        }
    }

    auto outside = physical_admissible.contains(outside_state);
    if (!outside) {
        return Output::failure(std::move(outside).error());
    }
    if (outside.value()) {
        return Output::failure({
            ErrorCode::invalid_argument, operation, "Physical admissibility includes state zero."
        });
    }

    auto admissible = product_universe.make_empty();
    if (!admissible) {
        return Output::failure(std::move(admissible).error());
    }
    auto target = product_universe.make_empty();
    if (!target) {
        return Output::failure(std::move(target).error());
    }

    auto empty = physical_admissible.is_empty();
    if (!empty) {
        return Output::failure(std::move(empty).error());
    }
    if (!empty.value()) {
        const auto memories = encoding.automaton_state_count();
        for (std::uint64_t id = 0; id < memories; ++id) {
            const AutomatonStateId memory{static_cast<std::uint32_t>(id)};
            auto accepting = automaton.is_accepting(memory);
            if (!accepting) {
                auto error = std::move(accepting).error();
                error.message += " [make_product_specification: automaton state " +
                    std::to_string(id) + "]";
                return Output::failure(std::move(error));
            }

            auto first = encoding.encode({StateId{1}, memory});
            if (!first) {
                return Output::failure(std::move(first).error());
            }
            const auto offset = first.value().value - 1;
            if constexpr (std::same_as<PhysicalSet, PackedStateSet> &&
                          std::same_as<ProductSet, PackedStateSet>) {
                detail::PackedStateSetWordWriter::add_shifted(
                    admissible.value(), physical_admissible, offset);
                if (accepting.value()) {
                    detail::PackedStateSetWordWriter::add_shifted(
                        target.value(), physical_admissible, offset);
                }
            } else {
                auto lifted = detail::visit_ordinary_members(physical_admissible,
                    [&](StateId physical) -> Result<void> {
                        const StateId product{offset + physical.value};
                        auto included = admissible.value().set(product, true);
                        if (!included || !accepting.value()) {
                            return included;
                        }
                        return target.value().set(product, true);
                    });
                if (!lifted) {
                    auto error = std::move(lifted).error();
                    error.message += " [make_product_specification: lifting automaton state " +
                        std::to_string(id) + "]";
                    return Output::failure(std::move(error));
                }
            }
        }
    }

    return Output::success({std::move(admissible).value(), std::move(target).value()});
}

} // namespace symbolic
