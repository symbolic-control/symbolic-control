# Certified numerical implementation

The stored `Real` values denote their exact represented values. Certified
evaluators enclose the mathematical point values, including any error in
constants and elementary functions. Derivative providers supply upper bounds
on absolute derivatives throughout the requested boxes.

Each basic arithmetic wrapper takes one adjacent representable step outward
after one IEEE operation. This encloses that operation in any IEEE rounding
direction when intermediate results use the declared type and gradual
underflow is active. Compose the wrappers to cover each intermediate error.
Keep the arithmetic configuration fixed while generating one transition
relation.

The numerical code requires IEC 559 arithmetic with `FLT_EVAL_METHOD == 0`.
Use GCC's standard floating-point semantics with exceptions masked. Builds
that enable fast math, finite-only math, associative math, or reciprocal
approximations are rejected when the compiler exposes those settings. The
enclosure and transition entry points check gradual underflow, including
flush-to-zero and denormals-are-zero modes on SSE2. A dependency must leave
the caller's supported arithmetic mode in effect.

The monotone enclosure uses the certified lower endpoint at the lower corner
and the certified upper endpoint at the upper corner. The derivative method
measures outward-rounded radii from the representable center returned by
`std::midpoint`. A zero-width coordinate or a zero derivative contributes
exactly zero. The method propagates positive contributions upward, then moves
the center evaluation endpoints outward by the resulting radius.

Successor mapping bounds positions in cell units before selecting closed-cell
intersections. It retains the full axis when an intermediate calculation
cannot bound a cell position more tightly. Nonperiodic exits use direct
comparisons with the stored endpoints. Periodic axes reduce the integer cell
range modulo the subdivision count, retaining both seam-adjacent cells when
the enclosure reaches the seam.

## Grid cell bounds

For an axis with exact endpoints `L` and `U`, boundary `j` is
`L + (j / n) * (U - L)`. The 32-bit indices and subdivision count are
exactly representable in `Real`. For an interior boundary, the width
and the fraction are nonnegative, so composing the basic wrappers
preserves the lower or upper inequality through multiplication and
addition. The resulting bounds can be tightened with `L` and `U`
because every boundary lies in the closed axis. The outer endpoints are
returned directly. If the upper width or offset bound overflows, `U`
is still a finite upper bound. Both endpoint buffers contain certified
closed bounds after a successful return, including for periodic axes
before normalization.

## Quantization and periodic normalization

Quantization interprets each finite binary64 coordinate as a signed
integer in units of 2^-1074, using its stored significand and exponent.
Each magnitude needs at most 2098 bits, a distance needs at most 2099
bits, and multiplying a distance by a 32-bit subdivision count needs
at most 2131 bits. A fixed 2144-bit stack integer covers these values.
Arithmetic on 32-bit words uses 64-bit intermediates for carries,
borrows, and products. Each operation fits its declared representation.

For a normalized coordinate `z`, the comparison with boundary `j`
is the integer comparison of `n * (z - L)` with `j * (U - L)` in the
same units. Binary search finds the owning cell and detects exact
equality. After a boundary policy selects coordinates, closed-cell
incidence is checked using the same comparisons, with both end cells
incident at a periodic seam.

A wrapped coordinate uses the Euclidean remainder of `x - L` by
`U - L` in these integer units. Binary long division computes the
remainder exactly even when a floating-point subtraction of the
endpoints would overflow. The result is converted back to `Real`
only if every required bit is representable. Otherwise quantization
returns `numerical_failure` because the boundary policy interface
expects an exact canonical observation. Coordinates already in the
canonical interval are returned directly. The workspace and fixed-size
integers allow successful grid-bound and quantization calls without
allocating memory, assuming the supplied policy itself is allocation-free.
