#pragma once

#include "task.hpp"

#include <symbolic/transitions/box_successor_cursor.hpp>

#include <limits>
#include <optional>

namespace robot {

// One row per ordinary (cell, command), in state-major order. Store every
// successor explicitly, including state zero for any possible physical exit.
class EagerTransitions {
public:
    struct Workspace {
        const EagerTransitions* owner;
        std::span<const std::uint32_t> remaining;
        bool started;
    };

    template<class Cursor>
    explicit EagerTransitions(const Cursor& cursor)
        : states_(cursor.ordinary_state_count()), commands_(cursor.command_count())
    {
        if (states_ > std::numeric_limits<std::uint32_t>::max() || !commands_ ||
            states_ > (offsets_.max_size() - 1) / commands_)
            throw std::length_error("Robot transition table exceeds its index range.");
        offsets_.reserve(states_ * commands_ + 1);
        offsets_.push_back(0);
        auto ws = checked(cursor.make_workspace());
        for (std::uint64_t state = 1; state <= states_; ++state) {
            for (std::uint64_t cmd = 1; cmd <= commands_; ++cmd) {
                checked(cursor.start(symbolic::StateId{state}, symbolic::CommandId{cmd}, ws));
                while (auto range = checked(cursor.next_range(ws))) {
                    for (auto id = range->first.value; id <= range->last.value; ++id)
                        successors_.push_back(static_cast<std::uint32_t>(id));
                }
                if (offsets_.back() == successors_.size())
                    throw std::logic_error("Physical abstraction returned an empty successor set.");
                offsets_.push_back(successors_.size());
            }
        }
    }

    std::uint64_t ordinary_state_count() const noexcept { return states_; }
    std::uint64_t command_count() const noexcept { return commands_; }
    std::size_t edge_count() const noexcept { return successors_.size(); }
    symbolic::Result<Workspace> make_workspace() const
    {
        return symbolic::Result<Workspace>::success({this, {}, false});
    }

    symbolic::Result<void> start(symbolic::StateId s, symbolic::CommandId u, Workspace& ws) const
    {
        using namespace symbolic;
        if (ws.owner != this)
            return Result<void>::failure({ErrorCode::incompatible_configuration, "EagerTransitions", "Foreign cursor."});
        ws.started = false;
        ws.remaining = {};
        if (s.value > states_ || !u.value || u.value > commands_)
            return Result<void>::failure({ErrorCode::invalid_identifier, "EagerTransitions", "Invalid state or command."});
        if (s == outside_state) {
            static constexpr std::uint32_t outside = 0;
            ws.remaining = {&outside, 1};
        } else {
            const std::size_t row = (s.value - 1) * commands_ + (u.value - 1);
            ws.remaining = std::span{successors_}.subspan(offsets_[row], offsets_[row + 1] - offsets_[row]);
        }
        ws.started = true;
        return Result<void>::success();
    }

    symbolic::Result<std::optional<symbolic::StateId>> next(Workspace& ws) const
    {
        using Output = symbolic::Result<std::optional<symbolic::StateId>>;
        if (ws.owner != this)
            return Output::failure({symbolic::ErrorCode::incompatible_configuration, "EagerTransitions", "Foreign cursor."});
        if (!ws.started)
            return Output::failure({symbolic::ErrorCode::invalid_argument, "EagerTransitions", "Start a valid query first."});
        if (ws.remaining.empty()) return Output::success(std::nullopt);
        const symbolic::StateId id{ws.remaining.front()};
        ws.remaining = ws.remaining.subspan(1);
        return Output::success(id);
    }

private:
    std::uint64_t states_, commands_;
    std::vector<std::size_t> offsets_;
    std::vector<std::uint32_t> successors_;
};

} // namespace robot
