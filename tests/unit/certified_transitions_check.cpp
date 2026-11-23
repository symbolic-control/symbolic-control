#include <symbolic/abstraction/box_successors.hpp>
#include <symbolic/core/certified_numerics.hpp>
#include <symbolic/reachability/bounded_derivative.hpp>
#include <symbolic/reachability/monotone.hpp>
#include <symbolic/transitions/box_successor_cursor.hpp>
#include <symbolic/transitions/on_demand.hpp>

#include <array>
#include <bit>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {

using namespace symbolic;

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template<class T>
T value(Result<T> result) {
    if (!result) {
        throw std::runtime_error(result.error().operation + " " + result.error().message);
    }
    return std::move(result).value();
}

void check_outward_steps() {
    constexpr auto infinity = std::numeric_limits<Real>::infinity();
    constexpr auto maximum = std::numeric_limits<Real>::max();
    constexpr auto normal = std::numeric_limits<Real>::min();
    constexpr auto tiny = std::numeric_limits<Real>::denorm_min();
    const auto largest_subnormal = std::nextafter(normal, Real{0});
    const std::array endpoints{
        -infinity, -maximum, -2.0, -1.0, -normal, -largest_subnormal, -tiny,
        -0.0, 0.0, tiny, largest_subnormal, normal, 1.0, 2.0, maximum, infinity,
        std::numeric_limits<Real>::quiet_NaN()
    };
    const auto same = [](Real actual, Real expected) {
        return std::isnan(expected) ? std::isnan(actual)
            : std::bit_cast<std::uint64_t>(actual) == std::bit_cast<std::uint64_t>(expected);
    };
    const auto check_value = [&](Real input) {
        check(same(step_up(input), std::nextafter(input, infinity)) &&
                  same(step_down(input), std::nextafter(input, -infinity)),
              "Outward step differs from nextafter");
    };

    const auto saved_rounding = std::fegetround();
    for (const int rounding : {FE_TONEAREST, FE_UPWARD, FE_DOWNWARD, FE_TOWARDZERO}) {
        check(std::fesetround(rounding) == 0, "Could not set test rounding");
        for (const auto input : endpoints) {
            check_value(input);
        }
        std::uint64_t bits = 1;
        for (unsigned i = 0; i < 8192; ++i) {
            bits = bits * 6364136223846793005ULL + 1;
            check_value(std::bit_cast<Real>(bits));
        }
    }
    check(std::fesetround(saved_rounding) == 0, "Could not restore rounding");
}

bool contains(const AxisSuccessors& axis, CellIndex cell) {
    for (std::size_t index = 0; index < axis.count; ++index) {
        const auto interval = axis.intervals.at(index);
        if (interval.first <= cell && cell <= interval.last) {
            return true;
        }
    }
    return false;
}

void check_box_mapper() {
    constexpr int grid_lower = -8;
    constexpr int grid_upper = 8;
    constexpr int width = grid_upper - grid_lower;
    for (const bool periodic : {false, true}) {
        for (const int divisions : {1, 2, 4, 10, 17}) {
            const auto grid = value(UniformGrid::create(std::array{
                GridAxis{-2, 2, static_cast<std::uint32_t>(divisions), periodic}
            }));
            const BoxSuccessorMapper mapper(grid);
            std::array<AxisSuccessors, 1> axes;
            for (int lower = -25; lower <= 25; ++lower) {
                for (int upper = lower; upper <= 25; ++upper) {
                    const std::array<Real, 1> lo{lower / 4.0};
                    const std::array<Real, 1> hi{upper / 4.0};
                    const auto view = value(mapper.map({lo, hi}, axes));
                    check(view.includes_outside ==
                              (!periodic && (lower < grid_lower || upper > grid_upper)),
                          "Incorrect outside-state flag");
                    const auto& axis = view.axes[0];
                    check(axis.count <= 2, "Invalid interval count");
                    if (axis.count == 2) {
                        check(axis.intervals[0].last + 1 < axis.intervals[1].first,
                              "Wrapped intervals overlap or are adjacent");
                    }

                    // Integer inequalities in quarter units avoid a rounded boundary oracle.
                    for (int cell = 0; cell < divisions; ++cell) {
                        bool touches = false;
                        for (int turn = periodic ? -2 : 0; turn <= (periodic ? 2 : 0); ++turn) {
                            const int first = grid_lower * divisions + (cell + turn * divisions) * width;
                            touches |= lower * divisions <= first + width && upper * divisions >= first;
                        }
                        check(contains(axis, static_cast<CellIndex>(cell)) == touches,
                              "Mapped cell range differs from the exact small-grid oracle");
                    }
                }
            }
        }
    }
}

void check_extreme_box_mapping() {
    constexpr Real normal = std::numeric_limits<Real>::min();
    constexpr std::array<Real, 1> point{3 * (normal / 4)};
    const auto grid = value(UniformGrid::create(std::array{GridAxis{0, normal, 4, false}}));
    const BoxSuccessorMapper mapper(grid);
    std::array<AxisSuccessors, 1> axes;
    const auto mapped = value(mapper.map({point, point}, axes));
    check(!mapped.includes_outside && contains(axes[0], 2) && contains(axes[0], 3),
          "Subnormal point lost an exact cell intersection");

#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
    const auto old = _mm_getcsr();
    _mm_setcsr(old | (1u << 15));
    const auto unsupported = mapper.map({point, point}, axes);
    _mm_setcsr(old);
    check(!unsupported && unsupported.error().code == ErrorCode::numerical_failure,
          "Flush-to-zero was accepted by the certified mapper");
#endif

    constexpr Real tiny = std::numeric_limits<Real>::denorm_min();
    const auto narrow = value(UniformGrid::create(std::array{GridAxis{0, tiny, 4, false}}));
    const std::array<Real, 1> endpoint{tiny};
    const auto edge = value(BoxSuccessorMapper(narrow).map({endpoint, endpoint}, axes));
    check(!edge.includes_outside && contains(axes[0], 3),
          "A tiny width lost the last cell at the upper endpoint");
}

struct AffineModel {
    struct Workspace {};
    bool decreasing = false;
    bool malformed = false;

    std::size_t state_dimension() const noexcept { return 2; }
    std::size_t command_dimension() const noexcept { return 1; }
    std::size_t disturbance_dimension() const noexcept { return 1; }
    Result<Workspace> make_workspace() const { return Result<Workspace>::success({}); }

    Result<void> evaluate_enclosed(
        ConstVectorView state, ConstVectorView command, ConstVectorView disturbance,
        MutableBoxView output, Workspace&) const
    {
        // All operands in these fixtures are small dyadic numbers.
        const Real first = state[0] + (decreasing ? -2 : 2) * state[1]
            + command[0] + 3 * disturbance[0];
        output.lower[0] = output.upper[0] = first;
        output.lower[1] = output.upper[1] = state[1] - command[0];
        if (malformed && state[0] < 0) {
            output.upper[0] = std::numeric_limits<Real>::infinity();
        }
        return Result<void>::success();
    }

    Result<void> bound(
        BoxView, ConstVectorView, BoxView, MutableDerivativeBoundsView output, Workspace&) const
    {
        output.state[0] = 1;
        output.state[1] = 2;
        output.state[2] = 0;
        output.state[3] = 1;
        output.disturbance[0] = 3;
        output.disturbance[1] = 0;
        return Result<void>::success();
    }
};

static_assert(RangeSuccessorProvider<BoxSuccessorCursor<MonotoneEnclosure<AffineModel>>>);

void check_affine_enclosures() {
    const std::array<Real, 2> state_lower{-1, 2}, state_upper{2, 6};
    const std::array<Real, 1> command{0.5}, disturbance_lower{-1}, disturbance_upper{3};
    const BoxView state{state_lower, state_upper}, disturbance{disturbance_lower, disturbance_upper};
    std::array<Real, 2> lower{}, upper{};
    const MutableBoxView output{lower, upper};

    const AffineModel increasing;
    const MonotoneEnclosure monotone(increasing, AssumeComponentwiseMonotone{});
    auto monotone_workspace = value(monotone.make_workspace());
    value(monotone.enclose(state, command, disturbance, output, monotone_workspace));
    check(lower == std::array<Real, 2>{0.5, 1.5}
              && upper == std::array<Real, 2>{23.5, 5.5},
          "Monotone affine extrema are incorrect");

    const AffineModel malformed{false, true};
    const MonotoneEnclosure invalid(malformed, AssumeComponentwiseMonotone{});
    auto invalid_workspace = value(invalid.make_workspace());
    const auto invalid_result = invalid.enclose(state, command, disturbance, output, invalid_workspace);
    check(!invalid_result && invalid_result.error().code == ErrorCode::numerical_failure,
          "Malformed unused corner endpoint was accepted");

    const AffineModel mixed{true};
    const auto bounded = value(BoundedDerivativeEnclosure<AffineModel, AffineModel>::create(mixed, mixed));
    auto bounded_workspace = value(bounded.make_workspace());
    value(bounded.enclose(state, command, disturbance, output, bounded_workspace));
    check(lower[0] <= -15.5 && upper[0] >= 7.5 && lower[1] <= 1.5 && upper[1] >= 5.5,
          "Bounded derivative enclosure missed an exact affine extremum");

    const auto dense_lower = lower, dense_upper = upper;
    constexpr std::array<std::size_t, 3> offsets{0, 3, 4};
    constexpr std::array<std::size_t, 4> columns{0, 1, 2, 1};
    constexpr std::array<Real, 4> magnitudes{1, 2, 3, 1};
    const auto sparse = value(SparseDerivativeBounds::create(
        2, 1, 1, offsets, columns, magnitudes));
    const auto sparse_enclosure =
        value(BoundedDerivativeEnclosure<AffineModel, SparseDerivativeBounds>::create(mixed, sparse));
    auto sparse_workspace = value(sparse_enclosure.make_workspace());
    value(sparse_enclosure.enclose(state, command, disturbance, output, sparse_workspace));
    check(lower == dense_lower && upper == dense_upper,
          "Sparse traversal changed the certified arithmetic result");

    const auto duplicate = SparseDerivativeBounds::create(
        2, 1, 1, offsets, std::array<std::size_t, 4>{0, 1, 1, 1}, magnitudes);
    check(!duplicate && duplicate.error().code == ErrorCode::invalid_argument,
          "Duplicate sparse indices were accepted");
    const auto out_of_range = SparseDerivativeBounds::create(
        2, 1, 1, offsets, std::array<std::size_t, 4>{0, 1, 3, 1}, magnitudes);
    check(!out_of_range && out_of_range.error().code == ErrorCode::invalid_argument,
          "Out-of-range sparse column was accepted");
    const auto bad_offsets = SparseDerivativeBounds::create(
        2, 1, 1, std::array<std::size_t, 3>{0, 5, 4}, columns, magnitudes);
    check(!bad_offsets && bad_offsets.error().code == ErrorCode::invalid_argument,
          "Decreasing sparse offsets were accepted");
    const auto bad_magnitude = SparseDerivativeBounds::create(
        2, 1, 1, offsets, columns,
        std::array<Real, 4>{1, 2, 3, std::numeric_limits<Real>::infinity()});
    check(!bad_magnitude && bad_magnitude.error().code == ErrorCode::invalid_bounds,
          "A nonfinite sparse bound was accepted");
}

struct CountingEnclosure {
    struct Workspace {};
    mutable std::size_t calls = 0;
    mutable bool fail_next = false;

    std::size_t state_dimension() const noexcept { return 2; }
    std::size_t command_dimension() const noexcept { return 1; }
    std::size_t disturbance_dimension() const noexcept { return 1; }

    Result<Workspace> make_workspace() const { return Result<Workspace>::success({}); }

    Result<void> enclose(BoxView, ConstVectorView command, BoxView disturbance,
                         MutableBoxView output, Workspace&) const
    {
        ++calls;
        if (std::exchange(fail_next, false)) {
            return Result<void>::failure({
                ErrorCode::backend_failure, "CountingEnclosure", "Injected enclosure failure."
            });
        }
        output.lower[0] = -0.25;
        output.upper[0] = 0.25;
        output.lower[1] = command[0] + disturbance.lower[0];
        output.upper[1] = command[0] + disturbance.upper[0];
        return Result<void>::success();
    }
};

void check_compact_grid_query() {
    const auto grid = value(UniformGrid::create(std::array{
        GridAxis{0, 32, 32, true}, GridAxis{0, 32, 32, false}
    }));
    constexpr std::array<Real, 3> levels{0.5, 31.5, 32.5};
    const auto commands = value(CartesianCommandSet::create(std::array{ConstVectorView{levels}}));
    const CountingEnclosure model;
    constexpr std::array<Real, 1> low{0}, high{1};
    const auto transitions = value(OnDemandTransitions<CountingEnclosure>::create(
        grid, commands, model, {low, high}));
    const BoxSuccessorCursor cursor(transitions);
    auto workspace = value(cursor.make_workspace());
    for (const auto state : {outside_state, StateId{1}, StateId{1024}}) {
        for (std::uint64_t id = 1; id <= levels.size(); ++id) {
            const CommandId command{id};
            value(cursor.start(state, command, workspace));
            bool ordinary = false, outside = false;
            while (auto range = value(cursor.next_range(workspace))) {
                outside |= range->first == outside_state;
                ordinary |= range->last.value > 0;
            }
            check(value(cursor.nonempty_within_ordinary_grid(state, command, workspace)) == (ordinary && !outside),
                  "Compact containment disagrees on wrapped, mixed or outside-only successors.");
            check(!cursor.next(workspace), "Compact query left a traversable cursor.");
        }
    }
    const BoxSuccessorCursor other(transitions);
    value(cursor.start({1}, {1}, workspace));
    check(!other.nonempty_within_ordinary_grid({1}, {1}, workspace) && value(cursor.next(workspace)).has_value(),
          "Foreign workspace changed a live cursor.");
    check(!cursor.nonempty_within_ordinary_grid({1}, {0}, workspace) && !cursor.next(workspace),
          "Invalid command did not invalidate a compatible workspace.");
    model.fail_next = true;
    const auto failed = cursor.nonempty_within_ordinary_grid({1}, {1}, workspace);
    check(!failed && failed.error().code == ErrorCode::backend_failure, "Compact query hid enclosure failure.");
}

void check_transition_cache() {
    const auto grid = value(UniformGrid::create(std::array{
        GridAxis{0, 32, 32, true}, GridAxis{0, 32, 32, false}
    }));
    constexpr std::array<Real, 2> levels{0.5, 32.5};
    const auto commands = value(CartesianCommandSet::create(std::array{ConstVectorView{levels}}));
    const CountingEnclosure model;
    constexpr std::array<Real, 1> zero{0.0}, shifted{1.0};
    using Transitions = OnDemandTransitions<CountingEnclosure>;
    const auto create = [&](const auto& disturbance, std::size_t budget) {
        return value(Transitions::create(std::cref(grid), std::cref(commands), std::cref(model),
                                         {disturbance, disturbance}, budget));
    };
    const auto cached = create(zero, 1024);
    const auto reference = create(zero, 0);
    auto warm = value(cached.make_workspace());
    auto cold = value(reference.make_workspace());
    const auto slots = warm.cache_statistics().slots;
    check(slots > 0 && slots < grid.cell_count() && cold.cache_statistics().slots == 0,
          "Transition cache did not respect its configured size");
    const auto undersized = create(zero, 1);
    check(value(undersized.make_workspace()).cache_statistics().slots == 0,
          "A sub-entry budget allocated cache slots");

    constexpr StateId state{1};
    constexpr CommandId command{1}, exits{2};
    const auto mapped = value(reference.successors(state, command, cold));
    value(cached.successors(state, command, warm));
    const auto hit = value(cached.successors(state, command, warm));
    check(hit.includes_outside == mapped.includes_outside &&
          hit.axes[0].count == 2 && hit.axes[0].count == mapped.axes[0].count &&
          contains(hit.axes[0], 0) && contains(hit.axes[0], 31) &&
          hit.axes[1].count == 1 && contains(hit.axes[1], 0),
          "A cache hit changed seam-crossing or ordinary successors");
    check(model.calls == 2 && warm.cache_statistics().hits == 1 &&
          warm.cache_statistics().misses == 1,
          "Repeated query rebuilt a cached enclosure");

    const auto copy = cached;
    value(copy.successors(state, command, warm));
    check(model.calls == 2, "An identical configuration copy missed the cache");

    const auto different = create(shifted, 1024);
    const auto distinct = value(different.successors(state, command, warm));
    check(contains(distinct.axes[1], 1) && !contains(distinct.axes[1], 0) &&
          model.calls == 3, "A different disturbance reused cached successors");

    // The next state with this stride and command maps to the same slot.
    value(cached.successors(StateId{1 + slots}, command, warm));
    value(cached.successors(state, command, warm));
    check(warm.cache_statistics().misses == 3 && model.calls == 5,
          "A hash collision returned the wrong entry");

    model.fail_next = true;
    const auto failure = cached.successors(state, exits, warm);
    check(!failure && failure.error().code == ErrorCode::backend_failure,
          "Failed enclosure did not propagate through the cache");
    check(value(cached.successors(state, exits, warm)).includes_outside &&
          value(cached.successors(state, exits, warm)).includes_outside &&
          warm.cache_statistics().misses == 5 && model.calls == 7,
          "A failed query was cached or an outside result lost its flag");
    check(value(cached.successors(outside_state, command, warm)).includes_outside &&
          model.calls == 7, "The absorbing state queried the enclosure");

    const auto saved_rounding = std::fegetround();
    const auto other_rounding = saved_rounding == FE_UPWARD ? FE_DOWNWARD : FE_UPWARD;
    check(std::fesetround(other_rounding) == 0, "Could not change rounding for the cache test");
    value(cached.successors(state, exits, warm));
    check(model.calls == 8 && warm.cache_statistics().misses == 6,
          "A result was reused under a different rounding configuration");
#if defined(__SSE2__) && (defined(__x86_64__) || defined(__i386__))
    const auto old = _mm_getcsr();
    _mm_setcsr(old | (1u << 15));
    const auto unsupported = cached.successors(state, exits, warm);
    _mm_setcsr(old);
    check(!unsupported && unsupported.error().code == ErrorCode::numerical_failure &&
          model.calls == 8, "A cache hit bypassed the gradual-underflow check");
#endif
    check(std::fesetround(saved_rounding) == 0, "Could not restore rounding");
}

struct ConstantModel {
    struct Workspace {};
    std::size_t state_dimension() const noexcept { return 1; }
    std::size_t command_dimension() const noexcept { return 0; }
    std::size_t disturbance_dimension() const noexcept { return 0; }
    Result<Workspace> make_workspace() const { return Result<Workspace>::success({}); }

    Result<void> evaluate_enclosed(
        ConstVectorView, ConstVectorView, ConstVectorView, MutableBoxView output, Workspace&) const
    {
        output.lower[0] = output.upper[0] = std::numeric_limits<Real>::max();
        return Result<void>::success();
    }

    Result<void> bound(
        BoxView, ConstVectorView, BoxView, MutableDerivativeBoundsView output, Workspace&) const
    {
        output.state[0] = 0;
        return Result<void>::success();
    }
};

void check_zero_contributions() {
    constexpr Real maximum = std::numeric_limits<Real>::max();
    const ConstantModel model;
    const auto bounded = value(
        BoundedDerivativeEnclosure<ConstantModel, ConstantModel>::create(model, model));
    auto workspace = value(bounded.make_workspace());
    const std::array<Real, 1> lo{-maximum}, hi{maximum};
    std::array<Real, 1> lower{}, upper{};
    value(bounded.enclose({lo, hi}, {}, {}, {lower, upper}, workspace));
    check(lower[0] == maximum && upper[0] == maximum,
          "A zero derivative contributed a fictitious radius");
    value(bounded.enclose({hi, hi}, {}, {}, {lower, upper}, workspace));
    check(lower[0] == maximum && upper[0] == maximum,
          "A singleton received a fictitious radius");

    const auto sparse = value(SparseDerivativeBounds::create(
        1, 0, 0, std::array<std::size_t, 2>{0, 0}, {}, {}));
    const auto enclosure = value(
        BoundedDerivativeEnclosure<ConstantModel, SparseDerivativeBounds>::create(model, sparse));
    auto sparse_workspace = value(enclosure.make_workspace());
    value(enclosure.enclose({lo, hi}, {}, {}, {lower, upper}, sparse_workspace));
    check(lower[0] == maximum && upper[0] == maximum,
          "An empty sparse row contributed a fictitious radius");
}

} // namespace

int main() {
    try {
        check_affine_enclosures();
        check_transition_cache();
        check_compact_grid_query();
        check_zero_contributions();
        check_outward_steps();
        check_box_mapper();
        check_extreme_box_mapping();
        std::cout << "Certified enclosure and successor mapping checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
