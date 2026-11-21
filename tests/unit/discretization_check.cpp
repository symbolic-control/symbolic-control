#include <symbolic/discretization/command_set.hpp>
#include <symbolic/discretization/quantizer.hpp>
#include <symbolic/reachability/monotone.hpp>
#include <symbolic/transitions/box_successor_cursor.hpp>

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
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

template<std::size_t Dimension>
struct QuantizationScratch {
    std::array<Real, Dimension> normalized{};
    std::array<CellIndex, Dimension> cells{};
    std::array<AxisBoundary, Dimension> boundaries{};

    QuantizationWorkspace view() noexcept
    {
        return {normalized, cells, boundaries};
    }
};

void check_periodic_ownership()
{
    constexpr auto tiny = std::numeric_limits<Real>::denorm_min();
    const auto grid = value(UniformGrid::create(std::array{GridAxis{0, 1, 10, true}}));
    const Quantizer quantizer(grid);
    QuantizationScratch<1> workspace;
    struct Example {
        Real x;
        std::uint64_t id;
        AxisBoundary boundary;
    };
    const std::array observations{
        Example{-0.1, 9, AxisBoundary::none},
        Example{-tiny, 10, AxisBoundary::none},
        Example{-2, 1, AxisBoundary::periodic_seam},
        Example{1, 1, AxisBoundary::periodic_seam},
        Example{1.125, 2, AxisBoundary::none},
        Example{std::nextafter(0.5, 0.0), 5, AxisBoundary::none},
        Example{0.5, 6, AxisBoundary::internal},
        Example{std::nextafter(0.5, 1.0), 6, AxisBoundary::none}
    };
    for (const auto& example : observations) {
        const auto result = value(quantizer.quantize(std::array{example.x}, workspace.view()));
        check(result == StateId{example.id} && workspace.boundaries[0] == example.boundary,
              "Periodic quantization changed the exact owner or classification");
        check(0 <= workspace.normalized[0] && workspace.normalized[0] < 1,
              "The normalized scratch value escaped the canonical interval");
    }

    const auto negative = value(UniformGrid::create(std::array{GridAxis{-2, -1, 2, true}}));
    const auto last = value(Quantizer(negative).quantize(std::array{-tiny}, workspace.view()));
    check(last == StateId{2} && workspace.boundaries[0] == AxisBoundary::none &&
          workspace.normalized[0] == std::nextafter(-1.0, -2.0),
          "A negative wrapped coordinate was rounded or classified incorrectly");

    const auto narrow = value(UniformGrid::create(std::array{GridAxis{0, tiny, 10, true}}));
    const auto huge_turns = value(Quantizer(narrow).quantize(std::array{1.0}, workspace.view()));
    check(huge_turns == StateId{1} && workspace.boundaries[0] == AxisBoundary::periodic_seam,
          "An exactly periodic value lost its seam after many turns");
}

struct SelectCells {
    std::array<CellIndex, 2> selection;

    Result<void> resolve(const UniformGrid&, ConstVectorView, std::span<const AxisBoundary>,
                         std::span<CellIndex> coordinates) const
    {
        std::ranges::copy(selection, coordinates.begin());
        return Result<void>::success();
    }
};

void check_custom_policy()
{
    const auto grid = value(UniformGrid::create(
        std::array{GridAxis{0, 2, 2}, GridAxis{0, 1, 10, true}}));
    const Quantizer permitted(grid, SelectCells{{0, 9}});
    const Quantizer invalid(grid, SelectCells{{1, 9}});
    QuantizationScratch<2> workspace;
    check(value(permitted.quantize(std::array{1., 1.}, workspace.view())) == StateId{19},
          "The custom policy could not choose an incident seam and boundary cell");

    const auto nonincident = invalid.quantize(std::array{0.5, 1.}, workspace.view());
    check(!nonincident && nonincident.error().code == ErrorCode::internal_invariant_violation,
          "The custom policy changed an interior cell");

    const auto unrepresentable = permitted.quantize(std::array{1., -0.1}, workspace.view());
    check(!unrepresentable && unrepresentable.error().code == ErrorCode::numerical_failure,
          "The custom policy was called with an inexact normalized observation");

    check(value(permitted.quantize(std::array{0.5, -0.1}, workspace.view())) == StateId{17},
          "A custom policy blocked exact quantization of an interior point");
    check(value(permitted.quantize(std::array{3., -0.1}, workspace.view())) == outside_state,
          "A nonperiodic exit was lost during periodic normalization");
}

void check_grid_bounds_and_ids()
{
    const auto grid = value(UniformGrid::create(
        std::array{GridAxis{17, 22, 10}, GridAxis{-1, 0, 1}, GridAxis{0, 65, 65}}));
    const auto state = value(grid.encode(std::array<CellIndex, 3>{8, 0, 61}));
    check(state == StateId{619}, "Grid ID order changed");
    std::array<CellIndex, 3> decoded{};
    value(grid.decode(state, decoded));
    check(decoded == std::array<CellIndex, 3>{8, 0, 61}, "Grid ID did not round trip");

    std::array<Real, 3> lower{}, upper{};
    const auto saved_rounding = std::fegetround();
    for (const int rounding : {FE_TONEAREST, FE_UPWARD, FE_DOWNWARD, FE_TOWARDZERO}) {
        check(std::fesetround(rounding) == 0, "Could not set test rounding");
        value(grid.cell_bounds(state, {lower, upper}));
        check(lower[0] <= 21 && 21.5 <= upper[0] && lower[1] == -1 && upper[1] == 0 &&
              lower[2] <= 61 && 62 <= upper[2],
              "Cached or uncached bounds lost an endpoint under a rounding mode");
    }
    check(std::fesetround(saved_rounding) == 0, "Could not restore rounding");

    constexpr auto max_cell = std::numeric_limits<CellIndex>::max();
    constexpr auto max_id = std::numeric_limits<std::uint64_t>::max();
    const auto huge_grid = value(UniformGrid::create(std::array{
        GridAxis{0, 1, max_cell}, GridAxis{0, 1, 641}, GridAxis{0, 1, 6700417}
    }));
    check(huge_grid.cell_count() == max_id, "Maximum StateId fixture was misconfigured");
    value(huge_grid.decode(StateId{max_id}, decoded));
    check(decoded == std::array<CellIndex, 3>{max_cell - 1, 640, 6700416},
          "Large grid decode truncated an identifier");
    check(value(huge_grid.encode(decoded)) == StateId{max_id}, "Maximum StateId did not round trip");
    value(huge_grid.cell_bounds(StateId{max_id}, {lower, upper}));
    check(upper == std::array<Real, 3>{1, 1, 1}, "The last cell lost an outer endpoint");
}

void check_command_order_and_validation()
{
    constexpr std::array<Real, 3> first{0.6, 0.0, 0.3};
    constexpr std::array<Real, 1> middle{2.5};
    constexpr std::array<Real, 2> last{-1.0, 1.0};
    const auto commands = value(CartesianCommandSet::create(
        std::array{ConstVectorView{first}, ConstVectorView{middle}, ConstVectorView{last}}));
    std::array<Real, 3> command{};
    for (std::uint64_t i = 0; i < commands.command_count(); ++i) {
        value(commands.command(CommandId{i + 1}, command));
        check(command == std::array<Real, 3>{first[i % 3], middle[0], last[i / 3]},
              "Command decoding changed the supplied order");
    }

    constexpr std::array<Real, 4> duplicates{2, -0.0, 1, +0.0};
    const auto duplicate = CartesianCommandSet::create(std::array{ConstVectorView{duplicates}});
    check(!duplicate && duplicate.error().code == ErrorCode::invalid_argument,
          "Signed zeros were accepted as distinct commands");

    constexpr std::array<Real, 1> infinity{std::numeric_limits<Real>::infinity()};
    const auto nonfinite = CartesianCommandSet::create(std::array{ConstVectorView{infinity}});
    check(!nonfinite && nonfinite.error().code == ErrorCode::invalid_argument,
          "A nonfinite command was accepted");

    constexpr std::array<Real, 2> binary{0, 1};
    std::array<ConstVectorView, 34> axes;
    axes.fill(binary);
    const auto wide = value(CartesianCommandSet::create(axes));
    std::array<Real, axes.size()> output{};
    value(wide.command(CommandId{wide.command_count()}, output));
    check(std::ranges::all_of(output, [](Real entry) { return entry == 1; }),
          "Large command decode truncated an identifier");
}

void check_underflow_mode()
{
#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
    constexpr auto tiny = std::numeric_limits<Real>::denorm_min();
    constexpr std::array<Real, 2> axis_values{0, tiny};
    const auto saved = _mm_getcsr();
    _mm_setcsr(saved | (1u << 6));
    const auto grid = UniformGrid::create(std::array{GridAxis{0, tiny, 1}});
    const auto commands = CartesianCommandSet::create(std::array{ConstVectorView{axis_values}});
    _mm_setcsr(saved);

    check(!grid && grid.error().code == ErrorCode::numerical_failure,
          "Unsupported underflow was misreported as invalid grid geometry");
    check(!commands && commands.error().code == ErrorCode::numerical_failure,
          "Unsupported underflow was misreported as a duplicate command");
#endif
}

struct ConstantCommandModel {
    struct Workspace {};

    std::size_t state_dimension() const noexcept { return 1; }
    std::size_t command_dimension() const noexcept { return 1; }
    std::size_t disturbance_dimension() const noexcept { return 0; }
    Result<Workspace> make_workspace() const { return Result<Workspace>::success({}); }

    Result<void> evaluate_enclosed(
        ConstVectorView, ConstVectorView command, ConstVectorView, MutableBoxView output,
        Workspace&) const
    {
        output.lower[0] = output.upper[0] = command[0];
        return Result<void>::success();
    }
};

void check_on_demand_integration()
{
    const auto grid = value(UniformGrid::create(std::array{GridAxis{0, 4, 4}}));
    constexpr std::array<Real, 2> command_values{2.5, 1.0};
    const auto commands = value(CartesianCommandSet::create(
        std::array{ConstVectorView{command_values}}));
    const ConstantCommandModel model;
    const MonotoneEnclosure enclosure(model, AssumeComponentwiseMonotone{});
    const auto transitions = value(OnDemandTransitions<decltype(enclosure)>::create(
        std::cref(grid), std::cref(commands), std::cref(enclosure), {}));
    const BoxSuccessorCursor cursor(transitions);
    auto workspace = value(cursor.make_workspace());

    value(cursor.start(StateId{2}, CommandId{1}, workspace));
    check(value(cursor.next(workspace)) == StateId{3}, "Command did not reach its interior cell");
    check(!value(cursor.next(workspace)), "An interior point added extraneous successors");

    value(cursor.start(StateId{2}, CommandId{2}, workspace));
    const auto range = value(cursor.next_range(workspace));
    check(range && range->first == StateId{1} && range->last == StateId{2},
          "An exact shared endpoint did not retain both incident successors");
    check(!value(cursor.next(workspace)), "Boundary range did not exhaust the traversal");
}

} // namespace

int main()
{
    try {
        check_periodic_ownership();
        check_custom_policy();
        check_grid_bounds_and_ids();
        check_command_order_and_validation();
        check_underflow_mode();
        check_on_demand_integration();
        std::cout << "Grid, command and quantization checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
