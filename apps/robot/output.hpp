#pragma once

#include "profile.hpp"
#include "task.hpp"

#include <filesystem>
#include <string_view>

namespace robot {

struct Options {
    std::uint64_t seed = 42;
    unsigned runs = 50;
    unsigned max_steps = 100;
    std::filesystem::path output = "robot-trajectories.json";
};

struct Trajectory {
    std::string_view group, status;
    std::vector<State> states;
    std::vector<Control> controls;
    std::vector<State> disturbances;
};

struct Counts {
    std::uint64_t cells, commands, edges, product_winning, initial_winning;
};

void save_json(const Options&, Counts, Measurement abstraction, Measurement synthesis,
               const std::vector<Trajectory>&);

} // namespace robot
