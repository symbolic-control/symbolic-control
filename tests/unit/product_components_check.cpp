#include <symbolic/execution/openmp.hpp>
#include <symbolic/sets/packed_state_set.hpp>
#include <symbolic/specifications/automaton.hpp>
#include <symbolic/specifications/product_specification.hpp>
#include <symbolic/specifications/region_set.hpp>
#include <symbolic/transitions/product_state.hpp>

#include <array>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {

using namespace symbolic;

void check(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template<class T>
T value(Result<T> result)
{
    if (!result) {
        throw std::runtime_error(result.error().operation + " " + result.error().message);
    }
    return std::move(result).value();
}

template<class T>
bool has_error(const Result<T>& result, ErrorCode code)
{
    return !result && result.error().code == code;
}

void check_dfa()
{
    constexpr AutomatonStateId initial{0}, accepting{1}, rejecting{2};
    constexpr std::array entries{accepting, rejecting, initial, initial, rejecting, rejecting};
    constexpr std::array target{accepting};
    const auto dfa = value(DenseDfa::create(3, 2, initial, entries, target, rejecting));

    check(value(dfa.next(initial, LabelId{0})) == accepting &&
          value(dfa.next(accepting, LabelId{1})) == initial &&
          value(dfa.next(rejecting, LabelId{0})) == rejecting &&
          value(dfa.is_accepting(accepting)) && !value(dfa.is_accepting(rejecting)),
          "DFA row indexing or acceptance is incorrect");
    check(has_error(dfa.next(initial, LabelId{2}), ErrorCode::invalid_identifier) &&
          has_error(dfa.is_accepting(AutomatonStateId{3}), ErrorCode::invalid_identifier),
          "DFA queries accepted out-of-range identifiers");

    check(has_error(DenseDfa::create(3, 3, initial, entries, target),
                    ErrorCode::dimension_mismatch),
          "DFA accepted a truncated transition table");
    check(has_error(DenseDfa::create(3, 2, initial, entries,
                                    std::array{accepting, accepting}),
                    ErrorCode::invalid_argument),
          "DFA accepted duplicate accepting states");
    check(has_error(DenseDfa::create(3, 2, initial, entries, target, initial),
                    ErrorCode::invalid_argument),
          "DFA accepted a rejecting sink with an outgoing transition");
    check(has_error(DenseDfa::create(3, 2, initial, entries, std::array{rejecting}, rejecting),
                    ErrorCode::invalid_argument),
          "DFA accepted an accepting rejecting sink");
    check(has_error(DenseDfa::create(3, 2, AutomatonStateId{3}, entries, target),
                    ErrorCode::invalid_identifier),
          "DFA accepted an invalid initial state");
    constexpr auto id_capacity = std::uint64_t{1} << 32;
    check(has_error(DenseDfa::create(id_capacity, id_capacity, initial, {}, {}),
                    ErrorCode::arithmetic_overflow),
          "DFA transition table size wrapped");
}

void check_product_encoding()
{
    const auto encoding = value(ProductStateSpace::create(7, 4));
    for (std::uint32_t memory = 0; memory < 4; ++memory) {
        for (std::uint64_t physical = 1; physical <= 7; ++physical) {
            const ProductState pair{StateId{physical}, AutomatonStateId{memory}};
            const auto encoded = value(encoding.encode(pair));
            check(encoded == StateId{physical + 7 * memory} && value(encoding.decode(encoded)) == pair,
                  "Product encoding changed the physical-fastest order");
        }
    }
    check(value(encoding.encode({outside_state, AutomatonStateId{3}})) == outside_state &&
          !value(encoding.decode(outside_state)),
          "The physical outside state did not collapse");
    check(has_error(encoding.encode({outside_state, AutomatonStateId{4}}),
                    ErrorCode::invalid_identifier) &&
          has_error(encoding.decode(StateId{29}), ErrorCode::invalid_identifier),
          "The product encoding accepted an invalid identifier");

    constexpr auto maximum = std::numeric_limits<std::uint64_t>::max();
    const auto wide = value(ProductStateSpace::create(maximum, 1));
    const ProductState last{StateId{maximum}, AutomatonStateId{0}};
    check(value(wide.encode(last)) == StateId{maximum} &&
          value(wide.decode(StateId{maximum})) == last,
          "The last representable product ID did not round trip");
    check(has_error(ProductStateSpace::create(maximum, 2), ErrorCode::arithmetic_overflow),
          "Product size wrapped instead of reporting overflow");
}

void check_packed_product_specification(PackedSetSimd simd)
{
    constexpr std::array<AutomatonStateId, 7> transitions{};
    constexpr std::array accepting{AutomatonStateId{0}, AutomatonStateId{3}, AutomatonStateId{6}};
    const auto dfa = value(DenseDfa::create(7, 1, AutomatonStateId{0}, transitions, accepting));
    for (const std::uint64_t cells : {1, 63, 64, 65, 127, 128, 129, 511, 512, 513, 1025}) {
        const auto encoding = value(ProductStateSpace::create(cells, dfa.state_count()));
        const auto universe = value(PackedStateSet::create(encoding.ordinary_state_count(), simd));
        auto physical = value(PackedStateSet::create(cells));

        const auto empty = value(make_product_specification(encoding, dfa, physical, universe));
        check(value(empty.admissible.is_empty()) && value(empty.target.is_empty()),
              "Lifting an empty physical set added product states");

        for (std::uint64_t cell = 1; cell <= cells; ++cell) {
            value(physical.set(StateId{cell}, cell % 3 != 0 || cell == cells));
        }
        const auto lifted = value(make_product_specification(encoding, dfa, physical, universe));
        for (std::uint64_t memory = 0; memory < dfa.state_count(); ++memory) {
            for (std::uint64_t cell = 1; cell <= cells; ++cell) {
                const StateId product{cells * memory + cell};
                const bool allowed = cell % 3 != 0 || cell == cells;
                check(value(lifted.admissible.contains(product)) == allowed &&
                      value(lifted.target.contains(product)) == (allowed && memory % 3 == 0),
                      "Lifting across words changed product membership");
            }
        }
        check(!value(lifted.admissible.contains(outside_state)) &&
              !value(lifted.target.contains(outside_state)),
              "Lifting added product state zero");
        const unsigned used = static_cast<unsigned>((encoding.ordinary_state_count() + 1) % 64);
        if (used != 0) {
            check((lifted.admissible.words().back() >> used) == 0 &&
                  (lifted.target.words().back() >> used) == 0,
                  "Lifting set padding bits beyond the product universe");
        }
    }
}

struct RegionFixture {
    using Set = PackedStateSet;
    struct Workspace {};
    const Set& universe;
    bool fail = false;

    std::uint64_t ordinary_state_count() const noexcept { return universe.ordinary_state_count(); }
    bool compatible_with(const Set& set) const noexcept { return universe.compatible_with(set); }
    Result<Workspace> make_workspace() const { return Result<Workspace>::success({}); }

    Result<RegionContainment> classify(StateId state, Workspace&) const
    {
        using Output = Result<RegionContainment>;
        switch (state.value) {
        case 1: return Output::success(RegionContainment::contained);
        case 2: return Output::success(RegionContainment::unresolved);
        case 3:
            if (!fail) {
                return Output::success(RegionContainment::not_contained);
            }
            return Output::failure({ErrorCode::backend_failure, "RegionFixture", "Injected failure."});
        default: throw std::runtime_error("Region classifier queried state zero or an invalid cell");
        }
    }
};

void check_region_sets()
{
    auto universe = value(PackedStateSet::create(3));
    universe.fill();
    const RegionFixture classifier{universe};
    const auto subset = value(build_region_set(classifier, universe, RegionSetMode::certified_subset));
    check(!subset.is_exact() && subset.unresolved_cells == 1 &&
          value(subset.states.contains(StateId{1})) && !value(subset.states.contains(StateId{2})) &&
          !value(subset.states.contains(StateId{3})) && !value(subset.states.contains(outside_state)),
          "Conservative region construction lost containment or uncertainty information");
    check(has_error(build_region_set(classifier, universe), ErrorCode::numerical_failure),
          "Exact region construction accepted unresolved cells");
    check(has_error(build_region_set(RegionFixture{universe, true}, universe,
                                     RegionSetMode::certified_subset),
                    ErrorCode::backend_failure),
          "Conservative region construction swallowed a dependency failure");
    const auto different = value(PackedStateSet::create(3));
    check(has_error(build_region_set(classifier, different), ErrorCode::incompatible_configuration),
          "Region construction accepted a different physical universe");
}

} // namespace

int main()
{
    try {
        check_dfa();
        check_product_encoding();
        check_packed_product_specification(PackedSetSimd::off);
        if (openmp_available()) {
            check_packed_product_specification(PackedSetSimd::openmp);
        }
        check_region_sets();
        std::cout << "DFA, product encoding and region checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
