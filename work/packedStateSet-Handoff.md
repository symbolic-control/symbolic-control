# PackedStateSet, Handoff to Diaa

**Implementation:** `src/sets/packed_state_set.cpp`  
**Local check:** `work/packed_state_set_check.cpp`
**Contributor:** `Zaina`
**Status:** `First implementation completed; local checks passed; shared validation and review pending`

## 1. Word boundaries and tail bits

For each count below, verify empty creation, `fill()`, and `clear()`.

| Ordinary count | Expected words | Final word after `fill()` |
|---:|---:|---|
| 0 | 1 | `0x0000000000000001` |
| 1 | 1 | `0x0000000000000003` |
| 63 | 1 | `0xFFFFFFFFFFFFFFFF` |
| 64 | 2 | `0x0000000000000001` |
| 65 | 2 | `0x0000000000000003` |
| 127 | 2 | `0xFFFFFFFFFFFFFFFF` |
| 128 | 3 | `0x0000000000000001` |

Expected behavior:

- Creation and `clear()` leave every membership bit zero.
- `fill()` includes exactly states `0…ordinary_state_count()`.
- After `fill()`, every preceding word equals `UINT64_MAX`.
- Unused high bits remain zero after all successful mutations.

**Contract rationale:** State zero occupies storage, so the universe contains `N + 1` identifiers.

## 2. Membership and invalid identifiers

With ordinary count `128`:

```text
Insert:   {0, 63, 64, 128}
Remove:   64
Expected: {0, 63, 128}
```

For each boundary count, query and modify identifiers `N + 1` and `UINT64_MAX`.

Expected results:

- `contains()` returns `invalid_identifier`.
- Both `set(id, true)` and `set(id, false)` return `invalid_identifier`.
- Failed `set()` calls leave membership unchanged.

**Contract rationale:** Only identifiers in `0…N` are valid; invalid identifiers must be rejected before storage access.

## 3. Universe compatibility

| Construction | Expected behavior |
|---|---|
| Copy an existing set | Compatible universe; independent membership |
| Call `make_empty()` on an existing set | Compatible, initially empty set |
| Call `create()` separately with the same count | Incompatible universe |

Modify a copy or compatible empty set and verify that the original remains unchanged.

For independently created sets, `equals()`, `assign()`, and binary set operations must report `incompatible_configuration`.

**Contract rationale:** Shared universe identity establishes compatibility; equal counts alone do not.

## 4. Exact operations and aliasing

Create `A` with ordinary count `128`. Derive compatible sets `B` and destination `D` using `A.make_empty()`.

Populate:

```text
A = {0, 1, 63, 64, 128}
B = {1, 2, 64, 65, 127}
```

| Operation | Expected membership |
|---|---|
| Union | `{0, 1, 2, 63, 64, 65, 127, 128}` |
| Intersection | `{1, 64}` |
| Difference `A − B` | `{0, 63, 128}` |

Repeat each operation with fresh fixtures:

```text
D.op(A, B)
A.op(A, B)
B.op(A, B)
D.op(A, A)
A.op(A, A)
```

Here, `op` means `assign_union`, `assign_intersection`, or `assign_difference`.

For identical operands, union and intersection return `A`; difference returns the empty set.

Initialize a separate destination with `fill()` to verify complete replacement. Distinct input objects must remain unchanged.

Also verify that `A.assign(A)` succeeds without changing membership.

**Contract rationale:** Results use operand values from before the operation, including when the destination aliases an operand.

## 5. Checks run

Compiled and executed the standalone check from the project root:

```powershell
g++ -std=c++20 -Wall -Wextra -Wpedantic -O0 -g -Iinclude work/packed_state_set_check.cpp src/sets/packed_state_set.cpp -o build/bin/packed_state_set_check.exe
```

```powershell
.\build\bin\packed_state_set_check.exe
```

Observed result:

```text
All PackedStateSet checks passed
```