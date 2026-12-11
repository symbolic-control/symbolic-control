# Symbolic Control

Symbolic Control is a C++20 library for synthesizing safety and reachability controllers. It includes two command-line applications.

- **`thermal`** chooses heater settings to keep a ring of rooms between 17 and 22 °C.
- **`robot`** simulates a mobile robot that must visit either R1 or R2, then reach R3 while avoiding R4 and the other waypoint. It exports trajectories as JSON.

## Installation and first run

Use GNU Make and a version of `g++` that supports C++20. On Ubuntu or Debian, install the build tools and run a three-room example.

```sh
sudo apt update
sudo apt install git build-essential
git clone https://github.com/symbolic-control/symbolic-control.git
cd symbolic-control
make -j4
printf '17 17.5 22\n' | build/bin/thermal --rooms 3 --observe
```

Look for `winning_states=1000`, `decision=apply_command` and `heaters=0 0 0.3`. Only the third heater turns on.

Run the remaining commands from the repository root. The build creates `build/lib/libsymbolic.a` and both programs in `build/bin/`. No further installation is needed for CPU runs.

## Thermal control

Set `--rooms N` to **at least 3**. Use `--threads T` to request a positive number of CPU workers. Without an observation, the program reports timings and how many states the controller can keep safe. Run `build/bin/thermal --help` for usage.

```sh
build/bin/thermal --rooms 3 --solver naive
build/bin/thermal --rooms 4 --solver generic --threads 4 --full-grid-pre --simd-enclosure
build/bin/thermal --rooms 1000000 --solver factored
```

| `--solver` | What it does | `--threads T` (default `1`) |
| --- | --- | --- |
| `generic` (default) | Computes transitions on demand. | Uses C++ threads, or OpenMP for `T > 1` in an OpenMP build. |
| `naive` | Stores all transitions for comparison on small rings. | One worker only. |
| `factored` | Uses each room and its two neighbors to choose a heater. Suitable for large rings. | `T > 1` requires `OPENMP=1` and an observation. |
| `common-heater` | Applies the same safe level (`0.3`) to every room. | One worker only. |
| `cuda` | Runs synthesis on an NVIDIA GPU. Requires `CUDA=1`. | Omit `--threads`. |

Start small. The `generic` and `cuda` grids contain `10^N` states and support at most 19 rooms. The `naive` solver stores `30^N` state-command pairs and its 32-bit state IDs allow at most 9 rooms. Memory can run out much earlier.

Two optional flags work only with `generic`. `--full-grid-pre` skips enumerating successors when checking against the full grid. `--simd-enclosure` computes lower and upper temperature bounds together.


## Robot navigation

```sh
build/bin/robot --output build/robot.json --seed 42 --runs 5 --max-steps 100
```

This simulates **seven trajectories** and preserves the sample JSON in the repository root. The console reports timings, winning initial cells and accepted trajectories. The JSON records states, controls, disturbances and outcomes.

| Option | Default | Effect |
| --- | --- | --- |
| `--output FILE` | `robot-trajectories.json` | Write or replace the JSON file. Its parent directory must exist. |
| `--seed N` | `42` | Set the random seed for the batch. |
| `--runs N` | `50` | Add runs from `(6.8, 9, 0)`. Use `0` for only the fixed starts at `(0.5, 4.5, 0)` and `(0.5, 4, 0)`. |
| `--max-steps N` | `100` | Limit controls per trajectory. Use `0` to evaluate only the initial state. |
| `-h`, `--help` | — | Print usage and exit. |

Numeric options take nonnegative integers. The program builds the full controller even with `--runs 0`.

### Plot trajectories (optional)

```sh
sudo apt install python3 python3-matplotlib
python3 apps/robot/plot_trajectories.py build/robot.json --output build/robot.png
```

To plot the included sample, replace `build/robot.json` with `robot-trajectories.json`. Choose a `.png`, `.pdf` or `.svg` output, or omit `--output` to open a window. Use `-h` or `--help` for usage.

## Build options and tests

| Command | Result |
| --- | --- |
| `make`, `make all` or `make apps` | Build both applications and the static library. |
| `make library` | Build only the library. |
| `make build/bin/thermal` or `make build/bin/robot` | Build one application and its dependencies with default settings. |
| `make check` | Run unit, integration and thermal command-line checks. |
| `make clean` | Delete all of `build/`, including results saved there. |

`-j4` allows four parallel build jobs. Pass settings to Make as `NAME=value`.

| Setting and default | How to change it |
| --- | --- |
| `OPT_LEVEL=2` | Use `0`, `1`, `2` or `3` for the corresponding GCC optimization level. |
| `LTO=0` | Set to `1` for link-time optimization with `gcc-ar`. |
| `NATIVE=0` | Set to `1` to target the build machine's CPU. |
| `AUTOVEC=1` | Set to `0` to disable ordinary automatic vectorization while retaining explicit SIMD kernels. |
| `OPENMP=0` | Set to `1` to enable OpenMP workers. |
| `CUDA=0` | Set to `1` to build the thermal GPU solver and enable `cuda-check`. |
| `CUDA_ARCH=80` | Use the GPU compute capability without the dot, e.g. `80` for 8.0. |

Run custom builds from `build/<profile>/bin/`. Make starts the profile name with `O<level>` and appends the enabled suffixes in this order — `-lto`, `-native`, `-openmp`, `-no-autovec`, `-cuda-sm<arch>`.

```sh
make -j4 OPENMP=1 apps check
build/O2-openmp/bin/thermal --rooms 4 --threads 4

make -j4 OPT_LEVEL=3 LTO=1 NATIVE=1 AUTOVEC=0 apps
build/O3-lto-native-no-autovec/bin/thermal --rooms 3 --simd-enclosure
```

Make also accepts `CXX` (default `g++`), `AR` (default `ar`), `THREAD_FLAGS` (default `-pthread`), `CPPFLAGS`, `CXXFLAGS`, `LDFLAGS` and `LDLIBS`. Setting `CXXFLAGS` replaces the default `-O2 -g -Wall -Wextra -Wpedantic` at `OPT_LEVEL=2`. Use `make -B` to rebuild after changing toolchain flags. Avoid `-ffast-math` and `-Ofast` because the numerical checks require IEEE arithmetic.

### CUDA (optional)

Use an NVIDIA GPU and a compatible CUDA Toolkit. Adjust both `CUDA_ARCH` and the executable path to match your GPU.

```sh
make -j4 CUDA=1 CUDA_ARCH=80 apps cuda-check
build/O2-cuda-sm80/bin/thermal --rooms 3 --solver cuda
```

Make locates `nvcc` on your path and infers the toolkit root. Override these with `NVCC=/path/to/cuda/bin/nvcc` and `CUDA_HOME=/path/to/cuda` if needed. The `cuda-check` target compares CPU and GPU results and runs a three-room example. Select `--solver cuda` explicitly even in a CUDA build.
