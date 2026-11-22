/**
 * @file worklist_options.hpp
 * @brief Options for reverse-indexed controller synthesis.
 */

#pragma once

#include <cstddef>

namespace symbolic {

enum class WorklistIndexing {
    full,              ///< One index row per ordinary state.
    admissible_only    ///< One index row per admissible ordinary state.
};

struct WorklistOptions {
    std::size_t max_bytes = 0; ///< Zero selects on-demand synthesis.
    WorklistIndexing indexing = WorklistIndexing::full;
    bool allow_fallback = true; ///< With a positive budget, allow on-demand fallback on cutoff.
    std::size_t index_worker_count = 1; ///< OpenMP limit for index construction, including the caller.
};

} // namespace symbolic
