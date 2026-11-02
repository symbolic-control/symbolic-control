/*
-In this file we define the Box structure used to represent an N-dimensional interval.
-A Box stores lower and upper bounds for each dimension.
-It is used to represent the Symbolic state cells, the disturbance sets and the reachable set
enclosures.
*/
#pragma once
#include "Types.hpp"

namespace symbolic {
    struct Box {
        Vector lower;
        Vector upper;
        std::size_t dimension() const {
            return lower.size();
        }
    };
}