/**
 * @file openmp.hpp
 * @brief Availability of the optional CPU OpenMP build profile.
 */

#pragma once

namespace symbolic {

/** @brief Returns whether this library was built with OpenMP. */
[[nodiscard]]
bool openmp_available() noexcept;

} // namespace symbolic
