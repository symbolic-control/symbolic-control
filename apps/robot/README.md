# Mobile robot baseline

Build and run from the repository root on Linux.

```sh
make -j4 build/bin/robot
build/bin/robot --output robot-trajectories.json
python3 apps/robot/plot_trajectories.py robot-trajectories.json --output robot-trajectories.png
```

The plotter requires Matplotlib. It can also save PDF and SVG. Omit its
`--output` argument to open an interactive window.

## Problem and solver

The example uses the one-second unicycle model from the course MATLAB files
`dynamics.m` and `specification.m`. The grid has 100 × 100 × 30 cells, with
periodic heading. The 15 controls are the Cartesian product of translational
speeds {0.25, 0.625, 1} and angular speeds {−1, −0.5, 0, 0.5, 1}.
Each disturbance coordinate lies in [−0.05, 0.05].

The serial baseline constructs the bounded-Jacobian image for **every**
ordinary cell and command. It stores an explicit list of physical successor
IDs for each pair, including the outside ID for possible exits. The MATLAB
code stores box endpoints, so its memory footprint can differ. Closed region
faces use the project's specification-aware boundary ownership. The framework's
serial reachability solver combines these transitions with the course automaton.
A command qualifies only when every possible successor is in an earlier winning
layer. Execution consumes the label of the initial observation, visits R1 or R2,
and reaches R3 without entering R4 or visiting the other waypoint in between.

## Measurements

- **Abstraction** starts before grid and command construction and ends when the
  physical successor table is complete.
- **Synthesis** includes labels, admissibility, product construction, the
  reachability fixed point, policy extraction and projection to winning initial
  physical cells. The physical table stays resident throughout.
- Each timer uses elapsed wall time. On Linux the program resets the process
  resident high-water mark via `/proc/self/clear_refs` at each phase start and
  reads `VmHWM` from `/proc/self/status` at phase end. Each peak is the
  **total resident memory during that phase**, in bytes in the JSON and MiB on
  the console. Growing the transition vector can temporarily hold both old and
  new arrays, so abstraction can peak above synthesis. Simulation, JSON output
  and plotting are outside both measurements.
- If the kernel does not expose a phase peak, `peak_rss_bytes` is `null`. If
  the reset is denied but the high-water mark is readable,
  `unreset_high_water_bytes` records that reading, which may span phases.

## Trajectory export

The default run exports the two example starts (0.5, 4.5, 0) and (0.5, 4, 0),
then 50 runs from (6.8, 9, 0). Each run starts with fresh controller memory.
The default seed is 42 and the horizon is 100 controls. Set `--seed`, `--runs`
or `--max-steps` to change them. A zero horizon still evaluates the initial
observation, and zero repetitions keeps the two examples. The seed covers the
whole batch in export order.

Each trajectory contains `states` as [x, y, theta] in canonical radians for
the heading, `controls` as [v, omega] and `disturbances` as [wx, wy, wtheta].
Control and disturbance number k transform state k into state k+1. The last
state is always present. The `status` distinguishes acceptance, a step limit,
physical exit, inadmissibility, DFA rejection and starting outside the winning
domain. The top-level JSON includes grid and region bounds, command values,
simulation settings, phase measurements and winning-cell counts.
