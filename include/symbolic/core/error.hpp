/**
 * @file error.hpp
 * @brief Host-side error categories and diagnostic information.
 */

#pragma once

#include <string>

namespace symbolic {

/**
 * @brief Identifies the category of an operational failure.
 *
 * Expected outcomes such as task completion, an outside-domain state,
 * or an unresolved mathematical query are represented separately.
 *
 * @note Enumerators have no stable serialized numeric representation.
 */
enum class ErrorCode {
    invalid_argument,             ///< An argument violates an API requirement.
    dimension_mismatch,           ///< Input or output dimensions are incompatible.
    invalid_bounds,               ///< Bounds violate the required ordering or finiteness.
    invalid_identifier,           ///< An identifier is invalid in the current configuration.
    arithmetic_overflow,          ///< A count, index, or arithmetic result exceeds its range.
    unsupported_configuration,    ///< The requested configuration is not supported.
    numerical_failure,            ///< Numerical computation cannot establish the required guarantee.
    resource_exhausted,            ///< Required memory or another resource is unavailable.
    incompatible_configuration,   ///< Objects or artifacts have incompatible configurations.
    backend_failure,              ///< An execution backend reports a failure.
    io_failure,                   ///< An input, output, or serialization operation fails.
    internal_invariant_violation  ///< An internal consistency condition is violated.
};

/**
 * @brief Owns diagnostic information describing an operational failure.
 *
 * Typically carried by the error alternative of Result<T>.
 * Callers should inspect code for programmatic handling and use operation
 * and message for diagnostic reporting.
 *
 * @note Construct with an explicit error code and descriptive context.
 * @note Strings own their contents; no borrowed string lifetime is required.
 * @note Construction and copying may allocate and throw. This type does not
 * guarantee allocation-free reporting under memory exhaustion.
 * @note Intended for host-side reporting, not device-kernel communication.
 */
struct Error {
    ErrorCode code;         ///< Machine-readable failure category.
    std::string operation;  ///< Operation reporting the failure, e.g. "UniformGrid::create".
    std::string message;    ///< Human-readable explanation; not a programmatic interface.
};

} 