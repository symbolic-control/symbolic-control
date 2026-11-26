#pragma once

#include "../../models/robot/unicycle.hpp"

#include <symbolic/discretization/command_set.hpp>
#include <symbolic/discretization/quantizer.hpp>
#include <symbolic/sets/packed_state_set.hpp>
#include <symbolic/specifications/automaton.hpp>
#include <symbolic/specifications/labeling.hpp>

#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace robot {

template<class T>
T checked(symbolic::Result<T> result)
{
    if (!result) throw std::runtime_error(result.error().operation + ": " + result.error().message);
    return std::move(result).value();
}

inline constexpr std::array axes{symbolic::GridAxis{0, 10, 100}, symbolic::GridAxis{0, 10, 100},
                                 symbolic::GridAxis{-pi, pi, 30, true}};
inline constexpr std::array speeds{0.25, 0.625, 1.0};
inline constexpr std::array turns{-1.0, -0.5, 0.0, 0.5, 1.0};

struct Region { const char* name; double xmin, xmax, ymin, ymax; };
inline constexpr std::array regions{Region{"R1", 4, 5, 8.5, 9.5}, Region{"R2", 8.5, 9.5, 2, 3},
                                    Region{"R3", 2, 3, 0.5, 1.5}, Region{"R4", 3, 7, 3, 7}};

inline std::uint8_t point_label(double x, double y)
{
    for (std::size_t i = 0; i < regions.size(); ++i) {
        const auto& r = regions[i];
        if (r.xmin <= x && x <= r.xmax && r.ymin <= y && y <= r.ymax) return i + 1;
    }
    return 0;
}

inline std::uint8_t interior_label(std::span<const symbolic::CellIndex> cell)
{
    // Each closed rectangle is aligned with the fixed 0.1 by 0.1 spatial grid.
    return point_label((cell[0] + 0.5) / 10, (cell[1] + 0.5) / 10);
}

struct RegionBoundaryPolicy {
    symbolic::Result<void> resolve(
        const symbolic::UniformGrid& grid, symbolic::ConstVectorView x,
        std::span<const symbolic::AxisBoundary> faces, std::span<symbolic::CellIndex> cell) const
    {
        using namespace symbolic;
        const auto wanted = point_label(x[0], x[1]);
        if (interior_label(cell) == wanted) return Result<void>::success();

        // Keep the default owner if compatible, otherwise choose the smallest
        // incident ID with the concrete label, including corners and the seam.
        std::array<CellIndex, 3> best{}, candidate{};
        std::uint64_t best_id = 0;
        for (unsigned mask = 0; mask < 8; ++mask) {
            bool incident = true;
            for (std::size_t i = 0; i < 3; ++i) {
                candidate[i] = cell[i];
                if ((mask & (1u << i)) == 0) continue;
                if (faces[i] == AxisBoundary::internal) --candidate[i];
                else if (faces[i] == AxisBoundary::periodic_seam) candidate[i] = grid.axes()[i].subdivisions - 1;
                else incident = false;
            }
            if (!incident || interior_label(candidate) != wanted) continue;
            auto id = grid.encode(candidate);
            if (!id) return Result<void>::failure(std::move(id).error());
            if (best_id == 0 || id.value().value < best_id) {
                best = candidate;
                best_id = id.value().value;
            }
        }
        if (!best_id)
            return Result<void>::failure({ErrorCode::incompatible_configuration, "RegionBoundaryPolicy",
                                          "No incident cell has the observed region label."});
        std::ranges::copy(best, cell.begin());
        return Result<void>::success();
    }
};

class Labels {
public:
    using Set = symbolic::PackedStateSet;
    struct Workspace {};
    Labels(const symbolic::UniformGrid& grid, const Set& universe)
        : universe_(universe), labels_(grid.cell_count() + 1)
    {
        std::array<symbolic::CellIndex, 3> coords{};
        for (std::uint64_t i = 1; i <= grid.cell_count(); ++i) {
            checked(grid.decode(symbolic::StateId{i}, coords));
            labels_[i] = interior_label(coords);
        }
    }
    std::uint64_t ordinary_state_count() const noexcept { return universe_.ordinary_state_count(); }
    std::uint64_t alphabet_size() const noexcept { return 5; }
    bool compatible_with(const Set& set) const noexcept { return universe_.compatible_with(set); }
    symbolic::Result<Workspace> make_workspace() const { return symbolic::Result<Workspace>::success({}); }
    symbolic::Result<symbolic::CellLabelResult> classify(symbolic::StateId id, Workspace&) const
    {
        using namespace symbolic;
        if (id == outside_state || id.value >= labels_.size())
            return Result<CellLabelResult>::failure({ErrorCode::invalid_identifier, "Labels", "Expected an ordinary cell."});
        return Result<CellLabelResult>::success(UniformCellLabel{LabelId{labels_[id.value]}});
    }
    bool obstacle(symbolic::StateId id) const { return labels_.at(id.value) == 4; }

private:
    const Set& universe_;
    std::vector<std::uint8_t> labels_;
};

inline symbolic::DenseDfa make_task()
{
    using namespace symbolic;
    constexpr AutomatonStateId a{0}, b{1}, c{2}, d{3}, e{4};
    // Columns are the ordinary region label, R1, R2, R3 and R4.
    constexpr std::array table{
        a, b, c, a, e,  // a: neither waypoint visited
        b, b, e, d, e,  // b: visited R1
        c, e, c, d, e,  // c: visited R2
        d, d, d, d, d,  // d: accepted
        e, e, e, e, e   // e: rejected
    };
    return checked(DenseDfa::create(5, 5, a, table, std::array{d}, e));
}

} // namespace robot
