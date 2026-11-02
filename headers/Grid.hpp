/*
-This file defines the state-space discretization.
-It maps continuous states to symbolic states, and symbolic states to their cells.
*/
#pragma once
#include "Types.hpp"
#include "Box.hpp"
#include <optional>

namespace symbolic {
    class Grid {
    private:
        Vector lower_;
        Vector upper_;
        std::vector<std::size_t> divisions_;
    public:
        Grid(Vector lower,Vector upper,std::vector<std::size_t> divisions);
        std::size_t dimension() const;
        std::size_t cellCount() const;
        Box cell(StateId state) const;
        StateId quantize(const Vector& x) const;
        StateId encode(const std::vector<std::size_t>& indices) const;
        std::vector<std::size_t> decode(StateId state) const;
    };
}