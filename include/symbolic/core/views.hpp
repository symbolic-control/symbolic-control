/**
 * @file views.hpp
 * @brief Numerical scalar type and non-owning views of contiguous vectors.
 */

#pragma once

#include <span>

namespace symbolic {

/**
 * @brief Default floating-point storage type for numerical computations.
 *
 * @note Using this type alone does not guarantee conservative rounding.
 * Numerical algorithms must satisfy their respective soundness contracts.
 */
using Real = double;

/**
 * @brief Read-only, non-owning view of a contiguous sequence of Real values.
 *
 * Creating or copying a view does not allocate storage or copy elements.
 * The backing storage must remain alive and valid whenever the view is used.
 *
 * @note Other writable aliases may modify the underlying elements.
 * @note Dimensions and mathematical validity are checked by consuming APIs.
 */
using ConstVectorView = std::span<const Real>;

/**
 * @brief Writable, non-owning view of a contiguous sequence of Real values.
 *
 * Element modifications affect the backing storage directly.
 * Creating or copying a view does not allocate storage or copy elements.
 * The backing storage must remain alive and valid whenever the view is used.
 *
 * @note A const VectorView still permits modification of its elements.
 * Use ConstVectorView to provide read-only access.
 * @note Concurrent access and overlapping buffers must satisfy the consuming
 * operation's synchronization and aliasing requirements.
 */
using VectorView = std::span<Real>;

}