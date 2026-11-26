#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include <symbolic/transitions/successor_provider.hpp>

namespace symbolic::thermal {

// One explicit successor list for every ordinary (cell, joint heater) pair.
// Rows are state-major. State 0 is the outside sink, including partial exits.
class NaiveTransitions {
public:
    NaiveTransitions(NaiveTransitions&&) noexcept = default;

    struct Workspace {
        const NaiveTransitions* owner;
        std::span<const std::uint32_t> remaining;
        bool started;
    };

    template<RangeSuccessorProvider Source>
    static Result<NaiveTransitions> materialize(const Source& source)
    {
        using Output = Result<NaiveTransitions>;
        constexpr auto operation = "NaiveTransitions::materialize";
        NaiveTransitions table(source.ordinary_state_count(), source.command_count());
        if (table.states_ > std::numeric_limits<std::uint32_t>::max()) {
            return Output::failure({ErrorCode::arithmetic_overflow, operation,
                                    "Explicit successor IDs exceed 32 bits."});
        }
        if (!table.commands_ || table.states_ > (table.offsets_.max_size() - 1) / table.commands_) {
            return Output::failure({ErrorCode::arithmetic_overflow, operation,
                                    "The explicit state-command row count exceeds container capacity."});
        }

        auto workspace = source.make_workspace();
        if (!workspace) return Output::failure(std::move(workspace).error());
        auto& cursor = workspace.value();
        try {
            table.offsets_.reserve(table.states_ * table.commands_ + 1);
            table.offsets_.push_back(0);
            for (std::uint64_t s = 1; s <= table.states_; ++s) {
                for (std::uint64_t u = 1; u <= table.commands_; ++u) {
                    auto started = source.start(StateId{s}, CommandId{u}, cursor);
                    if (!started) return Output::failure(std::move(started).error());
                    for (;;) {
                        auto next = source.next_range(cursor);
                        if (!next) return Output::failure(std::move(next).error());
                        if (!next.value()) break;
                        const auto [first, last] = *next.value();
                        if (first.value > last.value || last.value > table.states_) {
                            return Output::failure({ErrorCode::internal_invariant_violation, operation,
                                                    "The physical cursor returned an invalid successor range."});
                        }
                        for (auto id = first.value; id <= last.value; ++id) {
                            table.successors_.push_back(static_cast<std::uint32_t>(id));
                        }
                    }
                    table.offsets_.push_back(table.successors_.size());
                }
            }
        } catch (const std::bad_alloc&) {
            return Output::failure({ErrorCode::resource_exhausted, operation,
                                    "Insufficient memory for the explicit thermal transition table."});
        } catch (const std::length_error&) {
            return Output::failure({ErrorCode::resource_exhausted, operation,
                                    "The explicit thermal transition table exceeds container capacity."});
        }
        return Output::success(std::move(table));
    }

    std::uint64_t ordinary_state_count() const noexcept { return states_; }
    std::uint64_t command_count() const noexcept { return commands_; }
    std::size_t row_count() const noexcept { return offsets_.size() - 1; }
    std::size_t edge_count() const noexcept { return successors_.size(); }

    Result<Workspace> make_workspace() const { return Result<Workspace>::success({this, {}, false}); }

    Result<void> start(StateId s, CommandId u, Workspace& ws) const
    {
        if (ws.owner != this) {
            return Result<void>::failure({ErrorCode::incompatible_configuration, "NaiveTransitions::start", "Foreign cursor."});
        }
        ws.started = false;
        ws.remaining = {};
        if (s.value > states_ || u.value == 0 || u.value > commands_) {
            return Result<void>::failure({ErrorCode::invalid_identifier, "NaiveTransitions::start", "Invalid state or command."});
        }
        if (s == outside_state) {
            static constexpr std::uint32_t outside = 0;
            ws.remaining = {&outside, 1};
        } else {
            const std::size_t row = (s.value - 1) * commands_ + u.value - 1;
            ws.remaining = std::span{successors_}.subspan(offsets_[row], offsets_[row + 1] - offsets_[row]);
        }
        ws.started = true;
        return Result<void>::success();
    }

    Result<std::optional<StateId>> next(Workspace& ws) const
    {
        using Output = Result<std::optional<StateId>>;
        if (ws.owner != this) {
            return Output::failure({ErrorCode::incompatible_configuration, "NaiveTransitions::next", "Foreign cursor."});
        }
        if (!ws.started) {
            return Output::failure({ErrorCode::invalid_argument, "NaiveTransitions::next", "Start a valid query first."});
        }
        if (ws.remaining.empty()) return Output::success(std::nullopt);
        const StateId id{ws.remaining.front()};
        ws.remaining = ws.remaining.subspan(1);
        return Output::success(id);
    }

private:
    NaiveTransitions(std::uint64_t states, std::uint64_t commands) : states_(states), commands_(commands) {}
    std::uint64_t states_, commands_;
    std::vector<std::size_t> offsets_;
    std::vector<std::uint32_t> successors_;
};

static_assert(SuccessorProvider<NaiveTransitions>);

} // namespace symbolic::thermal
