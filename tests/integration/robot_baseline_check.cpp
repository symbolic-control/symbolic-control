#include "../../apps/robot/eager_transitions.hpp"

#include <iostream>
#include <numeric>

namespace {

using namespace robot;
using namespace symbolic;

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

void check_boundary_owners()
{
    const auto grid = checked(UniformGrid::create(axes));
    const Quantizer<RegionBoundaryPolicy> q(grid);
    std::array<CellIndex, 3> cell{};
    std::array<AxisBoundary, 3> faces{};
    State normalized{};
    auto owner = [&](State x) {
        const auto id = checked(q.quantize(x, {normalized, cell, faces}));
        if (id != outside_state) {
            checked(grid.decode(id, cell));
            require(interior_label(cell) == point_label(x[0], x[1]), "Wrong label on a closed region face");
        }
        return id;
    };
    for (const auto& r : regions) {
        for (double x : {r.xmin, std::midpoint(r.xmin, r.xmax), r.xmax})
            for (double y : {r.ymin, std::midpoint(r.ymin, r.ymax), r.ymax}) {
                const auto at_lower = owner({x, y, -pi});
                require(at_lower == owner({x, y, pi}), "Periodic seam has inconsistent ownership");
            }
    }
    owner({5, 9, 0});
    require(cell == std::array<CellIndex, 3>{49, 89, 14}, "Did not pick minimum compatible incident ID");
    owner({std::nextafter(7., 8.), 5, 0});
    require(interior_label(cell) == 0, "A point just outside the obstacle was rejected");
    require(owner({-0.1, 1, 0}) == outside_state, "Physical exit did not map to zero");
}

void check_eager_abstraction()
{
    // Exercise the entire table on a small grid, including partially exiting
    // images, heading wraparound and the absorbing outside state.
    constexpr std::array small_axes{GridAxis{0, 2, 2}, GridAxis{0, 2, 2}, GridAxis{-pi, pi, 4, true}};
    const auto grid = checked(UniformGrid::create(small_axes));
    const Quantizer q(grid);
    const auto commands = checked(CartesianCommandSet::create(std::array{ConstVectorView{speeds}, ConstVectorView{turns}}));
    const Unicycle model;
    using Enclosure = BoundedDerivativeEnclosure<Unicycle, Unicycle>;
    const auto enclosure = checked(Enclosure::create(model, model));
    const auto transitions = checked(OnDemandTransitions<Enclosure>::create(
        std::cref(grid), std::cref(commands), std::cref(enclosure), {noise_lower, noise_upper}, 0));
    const BoxSuccessorCursor cursor(transitions);
    auto cursor_ws = checked(cursor.make_workspace());
    const EagerTransitions eager(cursor);
    auto eager_ws = checked(eager.make_workspace());
    require(!eager.next(eager_ws), "An unstarted cursor looked like an empty row");
    checked(eager.start(outside_state, CommandId{1}, eager_ws));
    require(!eager.start(StateId{1}, CommandId{0}, eager_ws) && !eager.next(eager_ws),
            "An invalid command left an active cursor");
    bool saw_mixed_exit = false, saw_wrapped_step = false;
    std::uint64_t edges = 0;
    for (std::uint64_t i = 0; i <= grid.cell_count(); ++i) {
        State lo{}, hi{}, center{};
        if (i) {
            checked(grid.cell_bounds(StateId{i}, {lo, hi}));
            for (unsigned k = 0; k < center.size(); ++k) center[k] = std::midpoint(lo[k], hi[k]);
        }
        for (std::uint64_t j = 1; j <= commands.command_count(); ++j) {
            const CommandId command_id{j};
            checked(cursor.start(StateId{i}, command_id, cursor_ws));
            checked(eager.start(StateId{i}, command_id, eager_ws));
            std::vector<StateId> row;
            while (auto id = checked(cursor.next(cursor_ws))) {
                require(checked(eager.next(eager_ws)) == id, "Explicit row differs from physical successors");
                row.push_back(*id);
            }
            require(!checked(eager.next(eager_ws)), "Explicit row has extra successors");
            if (!i) {
                require(row == std::vector{outside_state}, "Outside state must be absorbing");
                continue;
            }
            edges += row.size();
            saw_mixed_exit |= row.size() > 1 && row.front() == outside_state;
            Control u{};
            checked(commands.command(command_id, u));
            for (const State& w : {noise_lower, State{}, noise_upper}) {
                const auto next = step(center, u, w);
                std::array<CellIndex, 3> coords{};
                std::array<AxisBoundary, 3> faces{};
                State normalized{};
                const auto id = checked(q.quantize(next, {normalized, coords, faces}));
                require(std::ranges::find(row, id) != row.end(), "A concrete step escaped the stored enclosure");
                if (id != outside_state && std::abs(next[2] - center[2]) > pi) saw_wrapped_step = true;
            }
        }
    }
    require(edges == eager.edge_count() && saw_mixed_exit && saw_wrapped_step,
            "Test missed the expected edge count, mixed exit or wrapped successor");
}

} // namespace

int main()
{
    try {
        check_boundary_owners();
        check_eager_abstraction();
        std::cout << "Robot boundary and explicit successor checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
