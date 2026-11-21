#include <symbolic/transitions/product_state.hpp>

#include <limits>

namespace symbolic {

Result<ProductStateSpace> ProductStateSpace::create(
    std::uint64_t physical_state_count,
    std::uint64_t automaton_state_count)
{
    using Output = Result<ProductStateSpace>;
    constexpr auto operation = "ProductStateSpace::create";
    constexpr auto max_automaton_states = std::uint64_t{1} << 32;

    if (physical_state_count == 0 ||
        automaton_state_count == 0 || automaton_state_count > max_automaton_states) {
        return Output::failure({
            ErrorCode::invalid_argument, operation,
            "The physical state count must be positive and the automaton count in [1, 2^32]."
        });
    }
    if (physical_state_count > std::numeric_limits<std::uint64_t>::max() / automaton_state_count) {
        return Output::failure({
            ErrorCode::arithmetic_overflow, operation, "The product state count is not representable."
        });
    }

    return Output::success(ProductStateSpace{
        physical_state_count, automaton_state_count, physical_state_count * automaton_state_count
    });
}

Result<StateId> ProductStateSpace::encode(ProductState state) const
{
    if (state.physical.value > physical_state_count_ ||
        state.automaton.value >= automaton_state_count_) {
        return Result<StateId>::failure({
            ErrorCode::invalid_identifier, "ProductStateSpace::encode",
            "The physical or automaton state is out of range."
        });
    }
    if (state.physical == outside_state) {
        return Result<StateId>::success(outside_state);
    }
    return Result<StateId>::success(
        StateId{state.physical.value + physical_state_count_ * state.automaton.value});
}

Result<std::optional<ProductState>> ProductStateSpace::decode(StateId state) const
{
    using Output = Result<std::optional<ProductState>>;
    if (state.value > product_state_count_) {
        return Output::failure({
            ErrorCode::invalid_identifier, "ProductStateSpace::decode",
            "The product state is out of range."
        });
    }
    if (state == outside_state) {
        return Output::success(std::nullopt);
    }

    const auto offset = state.value - 1;
    return Output::success(ProductState{
        StateId{offset % physical_state_count_ + 1},
        AutomatonStateId{static_cast<std::uint32_t>(offset / physical_state_count_)}
    });
}

} // namespace symbolic
