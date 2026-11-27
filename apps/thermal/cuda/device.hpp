#pragma once

#include "predecessor.hpp"

namespace symbolic::thermal::gpu {

// Input words use the PackedStateSet layout. Recorded IDs start at one.
using Record = void (*)(void*, std::uint64_t, std::uint32_t);
void check_capacity(const Grid& grid);
unsigned solve(const Grid& grid, const std::uint64_t* safe_words, Record record, void* context);

} // namespace symbolic::thermal::gpu
