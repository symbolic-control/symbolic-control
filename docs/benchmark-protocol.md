# Benchmark protocol

## Ablations

Compare one change at a time with the same commit, executable, model, fixed
partition, specification, and resource limits. Record the selected strategy,
worker count, memory budget, compiler profile, and machine. If a strategy can
fall back, record which path actually ran.

For storage and algorithm changes on the same symbolic relation, check that the
winning domain agrees. Compare policy decisions when both paths use the same
tie-break. Record wall time, peak resident memory, and transition queries. Run
several trials with alternating configurations and report the median and spread.

### Safety witness storage

Use `synthesize_safety_controller` with `SafetyWitnessStorage::buffered` and
`SafetyWitnessStorage::reuse_builder` for matched on-demand runs. Use an empty
`DensePolicyBuilder` for each trial. Both strategies keep the decisions of the
converged pass. Reuse trades the temporary witness pairs for a table reset per
pass, so measure both dense and sparse safety domains.

Set the predecessor's worker count to one for a serial comparison. The reverse
worklist is a separate experiment. A zero worklist budget forces the on-demand
solver.

### Algorithm and storage ablations

| Optimization | Baseline | Enabled |
| --- | --- | --- |
| Compact physical successor cache | `OnDemandTransitions::create(..., disturbance, 0)` | Pass a positive byte budget as the last argument. |
| Safety command pruning | `SafetySynthesisOptions{}` | Pass `SafetySynthesisOptions{.prune_failed_commands = true}` to `synthesize_safety_controller`. |
| Admissible-only reverse index | `WorklistIndexing::full` | Pass `WorklistIndexing::admissible_only` in `WorklistOptions` to either worklist solver. |
| Fused reachability set updates | `ReachabilitySetUpdates::separate` | Pass `ReachabilitySetUpdates::fused` to the on-demand reachability domain or controller solver. |

The transition cache budget covers entry and axis payload per workspace, so
total cache storage scales with the number of workers. Start each trial with
fresh workspaces. The cache reuses certified axis ranges within one rounding
configuration and provides hit, miss, and slot counts on direct
`OnDemandTransitions` workspaces. Measure both repeated queries and sweeps that
exceed the cache capacity.

Hold witness storage fixed when measuring safety command pruning. Pruning keeps
one width-selected command hint per state. Record the number of state-command
queries as well as synthesis time.

Use a positive worklist budget and set `allow_fallback = false` when comparing
layouts. The budget includes the compact state-ID map. The compact layout
saves rows and counters on sparse admissible sets and uses a binary search
to map each admissible successor to its row. A cutoff in strict mode reports
`resource_exhausted`.

Compare fused updates with the same packed state sets and predecessor strategy
in both runs. Record the number of reachability layers and check that both
modes select the same progress commands.

### OpenMP worker and SIMD ablations

`make OPENMP=1 check` builds and tests the OpenMP profile in a separate
build directory. The default build requires only the C++ thread backend.
A request for the OpenMP backend or explicit packed SIMD requires the
OpenMP profile. Run both profiles to exercise option validation.

| Control | Serial or ordinary path | OpenMP path |
| --- | --- | --- |
| On-demand predecessor | `PredecessorExecution{1}` for serial or `PredecessorExecution{n}` for C++ threads | `PredecessorExecution{n, PredecessorBackend::openmp}` in `ExplicitPredecessor::create` |
| Reverse-index construction | `WorklistOptions::index_worker_count = 1` | Set `index_worker_count` above one |
| Packed state-set operations | `PackedSetSimd::off` | `PackedSetSimd::openmp` in `PackedStateSet::create` |

Limits include the calling thread. OpenMP honors the process's processor
availability and runtime thread limit. An existing OpenMP team can call
the same operations without creating nested teams. For direct predecessor
benchmarks, read `Workspace::last_worker_count()` after the scan.

Workers query the fixed relation with independent workspaces. Use
thread-safe model and label providers, hold compiler options and cache
budget fixed, and compare C++ and OpenMP at the same actual worker count.
Disable the successor cache for a scheduling-only comparison. Use a
positive worklist budget with fallback disabled when timing index
construction. The budget includes all workers' edge staging allocations.
The ordered merge and worklist frontier run after staging.

Use `make OPENMP=1 NATIVE=1 AUTOVEC=0` for a matched scalar and explicit
SIMD comparison. GCC then disables automatic loop and SLP vectorization
for the ordinary kernels. The dedicated OpenMP SIMD translation unit
keeps its vectorizer enabled. Compare with `AUTOVEC=1` as well to
measure the gain over ordinary compiler-generated vectorization.
Packed SIMD applies to set combinations, fused reachability updates, and
the packed automaton product lift. Sets sharing a universe inherit its
SIMD choice. SIMD experiments can use one CPU worker.

### Parallel predecessor witness storage

Set `PredecessorExecution::witness_storage` to
`ParallelWitnessStorage::compact_reuse` to reuse per-worker witness buffers.
The `per_pass` mode keeps the temporary wide buffers for comparison. Keep
the backend, actual worker count, and safety witness strategy fixed.

Compact buffers store 1, 2, 4, or 8 bytes per accepted command according to
the number of available commands. Compare the first pass and later passes
using the same workspace. `Workspace::retained_witness_bytes()` measures
the retained compact payload after a pass. Peak RSS also accounts for
temporary allocations.

With safety command pruning enabled, compact mode reads the accepted
commands from the pruning hints after the parallel scan. Test pruning on
and off separately. In both cases the replay runs on the caller in state
order.

### Active candidate partitioning

Compare `PredecessorExecution::candidate_partition` set to
`CandidatePartition::equal_words` (default) and
`CandidatePartition::active_candidates`. The latter counts set bits
and balances their total across contiguous packed-word ranges. It uses
at most one worker per nonempty word.

Use candidate sets with both clustered and evenly spread membership.
Hold the backend, witness storage, and actual worker count fixed when
measuring the partitioning effect. Also record scans where the active mode
reduces the team size. Include the counting pass in the timing. Compare
output sets and ordered witnesses in both modes.

### Thermal solver ablation

The thermal app fixes the competition dynamics, the comfort box [17, 22],
ten half-degree cells and the heater levels {0, 0.3, 0.6} per room.
Compare the solvers in the same executable and at the same room count.

```sh
make apps
build/bin/thermal --rooms 4 --solver naive
build/bin/thermal --rooms 5 --solver generic
build/bin/thermal --rooms 5 --solver factored
printf '17 17.5 22\n' | build/bin/thermal --rooms 3 --solver factored --observe
```

The serial `naive` baseline constructs the full transition relation before
synthesis. There are `10^N` ordinary cells, `3^N` joint heater settings and `30^N`
state-command pairs. For each pair it evaluates the monotone corner enclosure
and stores every possible successor, including state zero if the box can exit
the comfort zone. One row offset per pair and one 32-bit ID per successor are
stored, plus a final end offset. The table stays resident during synthesis.

The baseline and serial `generic` solver use the same safety fixed point and
ascending command tie-break. `winning_states` counts ordinary cells in the
computed maximal controlled-invariant set. `winning_percent` uses `10^N` as
the denominator. The timings are elapsed seconds for abstraction and policy
synthesis. Their sum is `total_seconds`. Reading RSS, counting cells for
display and optional feedback I/O are outside these timers.

The baseline prints `abstraction_peak_rss_kib`, `synthesis_peak_rss_kib` and
`peak_rss_kib` in KiB (1,024 bytes). The last value is the larger process
high-water mark recorded at the two boundaries. On Linux, independent phase
peaks use `VmHWM` after resetting `/proc/self/clear_refs` at each phase start.
If the reset is denied, the process peak is still available on Linux.
macOS provides the process peak via `getrusage`. Unsupported measurements
print `unavailable`.

For example, this Linux trial allows 60 seconds and 8 GiB of virtual address
space. The subshell confines the memory limit to this run.

```sh
(ulimit -v 8388608 && timeout 60s build/bin/thermal --solver naive --rooms 4)
```

Keep the machine, build flags and memory limit fixed while increasing N.
Count only successful runs that report a completed policy within the budget.
A timeout or allocation failure is an incomplete run.

The default solver is `generic`. Its abstraction phase sets up the grid,
commands and on-demand transition provider. Its synthesis phase includes the
lazy transition queries and dense policy construction. `--threads N` sets its
worker limit. An OpenMP build uses the OpenMP backend for limits above one.

The `factored` solver builds a shared table of ordinary successor
ranges and possible exits using exact integer arithmetic. Each local entry
depends on the sum of the neighbouring cell digits, the room's own cell digit
and a heater digit. The original ordinary successors are the Cartesian product
of those ranges. The outside state is included when any local range can exit.

Synthesis keeps the heater digits that give a nonempty range inside the comfort
interval for each local row. Those masks certify the entire original grid
because every row has an available heater and heaters can be chosen
independently. The reported `common_heater` is found by intersecting all masks.
Both modes choose the smallest safe joint command for each observation.
In factored runs above the flat 64-bit state-count limit, state counts are
reported as `10^N`.

With `--observe`, both modes read one temperature per room from standard
input and print the heater vector for a winning observation. The timing
fields measure abstraction and synthesis. Use the same build, timing
boundaries and external peak RSS measurement for both strategies.

#### SIMD thermal enclosures

The generic solver's optional SIMD kernel computes the outward-rounded lower
and upper temperatures together in two double-precision lanes. It uses the
same rounding steps as the scalar evaluator. The on-demand transition queries
call the kernel during synthesis, including when the room count is the only
input.

```sh
make -j4 AUTOVEC=0 apps
thermal=build/O2-no-autovec/bin/thermal
"$thermal" --rooms 5 --solver generic --threads 1
"$thermal" --rooms 5 --solver generic --threads 1 --simd-enclosure
```

Compare synthesis time and verify that the winning domain and selected
commands agree. Disabling automatic vectorization leaves the explicit vector
operations available. To combine the enclosure kernel with OpenMP workers,
use the same OpenMP build and worker count for both runs.

#### Thermal observation I/O

| CLI option | Input | Output | Factored observation memory |
| --- | --- | --- | --- |
| `--observe --baseline-text-io` | Temperatures on stdin | Heater levels on stdout | 17 bytes/room on binary64 builds |
| `--observe` | Same temperatures | Same heater levels | 1 byte/room plus bounded stencil and text buffers |
| `--observe-digits CELLS.bin HEATERS.bin` | Cell digits in a binary file | Heater digits in a binary file | 64 KiB + 2 bytes of stencil buffers plus fixed bookkeeping and stream buffers |

The binary format is exactly one unsigned byte per room in ring order, with no
header, separators or newline. Input digits 0 through 9 use the same half-open
cells as the temperature quantizer. The upper endpoint 22 belongs to cell 9.
Output digits 0, 1 and 2 denote the respective levels 0, 0.3 and 0.6.
Only ordinary cells have an input encoding. Both solvers accept this format
and report the decision and synthesis statistics on stdout.

```sh
printf '\000\001\011' > cells.bin
build/bin/thermal --solver factored --rooms 3 --observe-digits cells.bin heaters.bin
od -An -tu1 heaters.bin    # 0 0 1
```

The factored reader checks the length and every digit while streaming the
input once. It stages the output next to its destination, fills the wraparound
command for room zero and publishes the completed file by rename. Use a
separate regular output path with space for `N` new bytes. An existing output
survives invalid input or a failed write.

For an I/O ablation, use the same solver, cells and build. Compare decoded
commands, whole-process wall time and peak RSS. Record whether files were
cached and whether output went to a file or a sink. The reported abstraction
and synthesis timers exclude observation I/O. If preprocessing a temperature
file into digits is part of the workload, time that step separately.

#### Three-room stencil ablation

Both factored observation formats accept `--stencil table|threshold|simd`.
The default `table` looks up the minimum safe heater. The other two modes fit
integer cutoffs to the synthesized masks and verify the selected digit for
all 19 neighbour sums and 10 own-cell digits. If a row disagrees, the requested
threshold mode reports an error. On the competition ring the resulting digit
is 1 when `left + right + (own >= 5) < 4`, and 0 otherwise.

| Mode | Computation |
| --- | --- |
| `table` | Looks up the allowed mask and selects its lowest set bit |
| `threshold` | Evaluates the certified rule with an ordinary C++ loop |
| `simd` | Evaluates the same rule across independent byte lanes using OpenMP SIMD |

The supplied GCC build enables the SIMD kernel even with one worker and the
default build profile. Use `AUTOVEC=0` to disable ordinary automatic
vectorization while retaining the explicit SIMD loop. This isolates the
table-to-threshold gain from the threshold-to-SIMD gain.

```sh
make -j4 AUTOVEC=0 apps
thermal=build/O2-no-autovec/bin/thermal
for mode in table threshold simd; do
    "$thermal" --rooms 10000000 --solver factored --stencil "$mode" \
        --observe-digits cells.bin "heaters-$mode.bin"
done
cmp heaters-table.bin heaters-threshold.bin
cmp heaters-table.bin heaters-simd.bin
```

Use `make OPENMP=1 AUTOVEC=0 apps` and the executable in
`build/O2-openmp-no-autovec/bin` to vary `--threads N` independently for
each kernel. One worker is the default. Each worker reads a window with two
halo digits and writes a disjoint slice of output. A worker gets at least
4,096 outputs when a team is used. Streaming processes at most 32,768 outputs
per window, so at most eight workers participate. This bound applies to the
CLI buffers. Direct callers can pass larger disjoint windows to
`evaluate_window_unchecked` after validating the input digits.

Measure the window kernel separately from full-process time. Keep the input
file, output destination type, compiler target, worker count and cache
conditions fixed when comparing modes. `synthesis_seconds` includes the
threshold check when selected. Command evaluation occurs after synthesis.

#### Common-heater certificate

`--solver common-heater` tests legal heater levels in digit order. Exact integer
extrema of one affine room over the full comfort box suffice for every room in
the homogeneous ring. For heater 0.3 the image is [17.081, 21.721] degrees,
inside [17, 22]. Repeating this heater preserves every ordinary cell, so the
entire specified box is the maximal safety domain. Other configurations that
fail this certificate require a different solver.

The certificate stores a digit and a room count. Synthesis takes constant work
in the number of rooms, with no local transition table or global identifiers.
The reported abstraction time is zero. This policy selects a common safe
heater even in cells where the factored minimum-heater controller turns it off.

```sh
build/bin/thermal --rooms 1000000000 --solver common-heater
build/bin/thermal --rooms 3 --solver common-heater --observe-cells cells.bin
```

`--observe` (temperatures on stdin) and `--observe-cells FILE` (binary digits)
validate one entry per room and report `broadcast_digit` and `repeat` for a
winning observation. `--observe-digits INPUT OUTPUT` also writes one digit per
room to a binary file. Validation and expanded output take linear time with
bounded working memory. Measure these separately from certificate construction.

#### Full-grid predecessor

Use `--full-grid-pre` with the generic thermal solver, or set
`PredecessorExecution::full_grid_shortcut = true`. The default is off.
When the target contains every ordinary state and excludes the outside state,
a box cursor accepts a command exactly when every axis has an ordinary
successor and the enclosure excludes the outside state. The cursor validates
the same transition and reports provider errors. This avoids enumerating a
Cartesian product while preserving the first winning command. Other targets
and providers without the compact query use the existing traversal.

Target recognition reads at most one packed word per 64 states, once per
batch or per standalone `find()`. The box containment check takes linear
work in the number of axes after the enclosure and its grid ranges are
available. It needs no extra storage proportional to the number of states.
The generic solver still stores the domain and selected commands explicitly.

```sh
build/bin/thermal --rooms 5 --solver generic
build/bin/thermal --rooms 5 --solver generic --full-grid-pre
```

Compare `synthesis_seconds` with the same room and worker counts. Short
successor ranges and early rejections can give either mode a smaller time.

#### CUDA on-demand thermal synthesis

The optional CUDA backend solves the explicit thermal safety game on one
NVIDIA GPU. A thread tests one current grid cell at a time and searches joint
heater commands in the CPU order. It computes lower and upper successor
coordinates on demand using binary64 outward rounding, rejects exits, and
checks successor ranges against the current winning-set candidate. A warp
packs its 32 membership decisions into one word of a second bitset. The host
waits for each pass before testing convergence and exchanging the two bitsets.
The converged command IDs are downloaded and recorded in the ordinary dense
policy, which supports the same observation interface as the CPU solver.

On an allocated A100 node, load the site's CUDA toolkit and C++20 host compiler.
The Makefile builds CPU sources with the host compiler and the CUDA translation
unit with nvcc in C++17 mode. CUDA_ARCH is the compute capability without a dot.
Use CUDA_HOME to specify the toolkit root if necessary.

```sh
make -j4 CUDA=1 CUDA_ARCH=80 apps cuda-check
thermal=build/O2-cuda-sm80/bin/thermal
"$thermal" --rooms 6 --solver generic --threads 1
"$thermal" --rooms 6 --solver cuda
```

The two runs use the same executable. Report abstraction_seconds,
synthesis_seconds and total_seconds, winning_states, the GPU model and room
count. GPU context initialization and the capacity check are charged to
abstraction. Synthesis includes device allocation, initial upload, all
fixed-point passes, blocking transfers, and construction of the host policy.
The CPU thread-count flag is for CPU runs. The CUDA backend uses the current
visible GPU; one job needs one GPU. It supports the homogeneous benchmark
thermal ring, ten cells and three commands per room.

For M = 10^N ordinary cells, the principal device allocations are two
32-bit-word domain bitsets (4 bytes per 32 IDs each) and one dense command
array with M+1 entries. The entry width is 1, 2 or 4 bytes according to
3^N. Runtime overhead and per-thread workspace use additional GPU memory.
Host peak RSS measures host memory only. cuda-check compares the CUDA policy
cell by cell with the generic CPU policy on a three-room full target and a
smaller target that needs multiple passes.
