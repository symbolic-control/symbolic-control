#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>

#include <symbolic/core/certified_numerics.hpp>
#include <symbolic/reachability/bounded_derivative.hpp>

namespace robot {

using State = std::array<double, 3>;
using Control = std::array<double, 2>;
inline constexpr double pi = std::numbers::pi_v<double>;
inline constexpr State noise_lower{-0.05, -0.05, -0.05};
inline constexpr State noise_upper{0.05, 0.05, 0.05};

// One sample is one second. The symbolic image is unwrapped. Only observations
// passed to the controller use the canonical heading interval [-pi, pi).
inline State step(const State& x, const Control& u, const State& w)
{
    double heading = x[2] + u[1] + w[2];
    if (heading >= pi) heading -= 2 * pi;
    if (heading < -pi) heading += 2 * pi;
    return {x[0] + u[0] * std::cos(x[2]) + w[0],
            x[1] + u[0] * std::sin(x[2]) + w[1], heading};
}

class Unicycle {
    struct Interval { double lo, hi; };

    // Interval Taylor sums on |theta| <= 4. After the final term, Taylor's
    // remainder is <= 4^25/25! (cos) or 4^26/26! (sin), both below 2^-33.
    static Interval trig(double theta, bool sine)
    {
        using namespace symbolic;
        const double a = std::abs(theta);
        const Interval square{mul_down(a, a), mul_up(a, a)};
        Interval term = sine ? Interval{a, a} : Interval{1, 1};
        Interval sum = term;
        for (int k = 1; k <= 12; ++k) {
            const int degree = 2 * k + static_cast<int>(sine);
            const double denominator = degree * (degree - 1);
            term = {std::max(0.0, div_down(mul_down(term.lo, square.lo), denominator)),
                    div_up(mul_up(term.hi, square.hi), denominator)};
            if (k % 2 == 1)
                sum = {sub_down(sum.lo, term.hi), sub_up(sum.hi, term.lo)};
            else
                sum = {add_down(sum.lo, term.lo), add_up(sum.hi, term.hi)};
        }
        sum = {sub_down(sum.lo, 0x1p-33), add_up(sum.hi, 0x1p-33)};
        return sine && theta < 0 ? Interval{-sum.hi, -sum.lo} : sum;
    }

public:
    struct Workspace {
        double heading = std::numeric_limits<double>::quiet_NaN();
        std::array<Interval, 2> direction{};
    };
    std::size_t state_dimension() const noexcept { return 3; }
    std::size_t command_dimension() const noexcept { return 2; }
    std::size_t disturbance_dimension() const noexcept { return 3; }
    symbolic::Result<Workspace> make_workspace() const { return symbolic::Result<Workspace>::success({}); }

    symbolic::Result<void> evaluate_enclosed(
        symbolic::ConstVectorView x, symbolic::ConstVectorView u, symbolic::ConstVectorView w,
        symbolic::MutableBoxView out, Workspace& ws) const
    {
        using namespace symbolic;
        if (x.size() != 3 || u.size() != 2 || w.size() != 3 ||
            out.lower.size() != 3 || out.upper.size() != 3)
            return Result<void>::failure({ErrorCode::dimension_mismatch, "Unicycle", "Expected 3/2/3 coordinates."});
        if (!all_finite(x) || !all_finite(u) || !all_finite(w) || std::abs(x[2]) > 4)
            return Result<void>::failure({ErrorCode::invalid_argument, "Unicycle", "Invalid model input or heading."});

        if (ws.heading != x[2]) {
            ws.direction = {trig(x[2], false), trig(x[2], true)};
            ws.heading = x[2];
        }
        for (std::size_t i = 0; i < 2; ++i) {
            const auto [lo, hi] = ws.direction[i];
            out.lower[i] = add_down(add_down(x[i], mul_down(u[0], u[0] >= 0 ? lo : hi)), w[i]);
            out.upper[i] = add_up(add_up(x[i], mul_up(u[0], u[0] >= 0 ? hi : lo)), w[i]);
        }
        out.lower[2] = add_down(add_down(x[2], u[1]), w[2]);
        out.upper[2] = add_up(add_up(x[2], u[1]), w[2]);
        if (!all_finite(out.lower) || !all_finite(out.upper))
            return Result<void>::failure({ErrorCode::numerical_failure, "Unicycle", "Nonfinite point enclosure."});
        return Result<void>::success();
    }

    // Entrywise absolute derivative bounds from dynamics.m, row major.
    symbolic::Result<void> bound(
        symbolic::BoxView state, symbolic::ConstVectorView u, symbolic::BoxView noise,
        symbolic::MutableDerivativeBoundsView out, Workspace&) const
    {
        using namespace symbolic;
        if (state.lower.size() != 3 || state.upper.size() != 3 || noise.lower.size() != 3 ||
            noise.upper.size() != 3 || u.size() != 2 || out.state.size() != 9 || out.disturbance.size() != 9)
            return Result<void>::failure({ErrorCode::dimension_mismatch, "Unicycle::bound", "Expected two 3x3 matrices."});
        if (!all_finite(u) || !detail::valid_enclosed_box(state) || !detail::valid_enclosed_box(noise))
            return Result<void>::failure({ErrorCode::invalid_bounds, "Unicycle::bound", "Invalid box or command."});
        const double v = std::abs(u[0]);
        const std::array jacobian{1., 0., v, 0., 1., v, 0., 0., 1.};
        constexpr std::array identity{1., 0., 0., 0., 1., 0., 0., 0., 1.};
        std::ranges::copy(jacobian, out.state.begin());
        std::ranges::copy(identity, out.disturbance.begin());
        return Result<void>::success();
    }
};

} // namespace robot
