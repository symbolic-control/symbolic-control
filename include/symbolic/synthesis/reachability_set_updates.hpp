/**
 * @file reachability_set_updates.hpp
 * @brief Set-update strategy for on-demand reachability synthesis.
 */

#pragma once

namespace symbolic {

enum class ReachabilitySetUpdates {
    separate,  ///< Use the generic set operations.
    fused      ///< Update membership and test termination in one packed pass.
};

} // namespace symbolic
