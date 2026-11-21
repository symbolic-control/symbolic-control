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
relation. On the supported binary64 layout, a step between two normal values
increments or decrements the integer encoding according to the sign and
direction. All other cases use `std::nextafter`.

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

Axes with at most 64 subdivisions can cache both bounds of each interior
boundary. These bounds use the same formulas as individual queries. A query
uses the cache when its rounding configuration matches construction and uses
the formulas directly otherwise. Storage is bounded per axis and is shared by
all threads using the grid.

## Quantization and periodic normalization

Quantization interprets each finite binary64 coordinate as a signed
integer in units of 2^-1074, using its stored significand and exponent.
Each magnitude needs at most 2098 bits, a distance needs at most 2099
bits, and multiplying a distance by a 32-bit subdivision count needs
at most 2131 bits. A fixed 2144-bit stack integer covers these values.
Arithmetic on 32-bit words uses 64-bit intermediates for carries,
borrows, and products. Each operation fits its declared representation.

For a coordinate `z` in the canonical interval, first bound the scaled
position `n * (z - L) / (U - L)` with outward-rounded operations. An interval
strictly inside one cell proves its interior ownership. When the bounds
touch a grid boundary or the interval calculation overflows, compare
`n * (z - L)` with `j * (U - L)` as integers. Binary search finds the owner
and detects exact equality. The default cell and the boundary classification
identify every incident cell, so custom policy choices can be checked without
repeating coordinate arithmetic.

A wrapped coordinate uses the Euclidean remainder of `x - L` by
`U - L` in these integer units. Binary long division computes it exactly
even when a floating-point subtraction of the endpoints would overflow.
The quantizer classifies that exact offset directly. An unrepresentable
canonical coordinate is rounded down for the scratch observation. If ownership requires a custom boundary policy,
every canonical coordinate must be exactly representable for the call to
proceed. This preserves the policy's ability to test predicates on the exact
observation. Successful grid-bound and quantization calls need no heap
allocation when the supplied policy is allocation-free.
