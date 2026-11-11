# Architecture

## 1. Architectural scope and design principles

This document defines the framework’s modules, dependency boundaries, public APIs, data ownership, and execution model. It provides the implementation reference for contributors working independently on different components.

The architecture implements the capabilities defined in [requirements.md](requirements.md) and preserves the guarantees defined in [mathematical-contracts.md](mathematical-contracts.md). Mathematical definitions are referenced rather than duplicated.

### 1.1 Initial implementation scope

The initial implementation targets C++20, with GCC as the primary compiler and GNU Make as the build system.

It provides a complete CPU execution path for robot navigation and temperature regulation:

- Model and problem configuration.
- State quantization and physical input decoding.
- Monotonicity-based and derivative-bound-based reachable-set enclosures.
- Symbolic transition construction and access.
- Safety, reachability, and finite-task automaton synthesis.
- Execution of the synthesized controller.

GPU acceleration, alternative transition representations, and additional optimization techniques are optional extensions. Their absence must not prevent building or using the CPU implementation.

### 1.2 Responsibility and dependency boundaries

Each module owns a coherent responsibility and exposes only the operations needed by its consumers.

Dependencies must be explicit and acyclic. Shared foundational types must not depend on application models, synthesis algorithms, hardware backends, or file formats.

Application-specific dynamics and specifications are supplied through defined interfaces. Generic algorithms must not branch on application names.

Configuration parsing, serialization, and presentation remain outside numerical and synthesis kernels.

### 1.3 Interfaces based on required operations

Public interfaces express the operations required by their consumers without unnecessarily prescribing storage representations.

In particular, synthesis must be able to determine whether a command has nonempty successors entirely contained in a candidate domain without requiring an allocated list of every successor.

Enumeration remains available where required for validation or algorithm implementation. Optimized representations may provide equivalent operations directly.

The initial framework implements a small set of concrete components. Additional interfaces are introduced when they support an identified use case.

### 1.4 Composition and execution

Frequently executed model, enclosure, and transition operations should support compile-time composition so that implementations can be inlined and specialized.

Runtime selection of applications, algorithms, and hardware backends occurs at setup or at coarse execution boundaries. A module interface does not inherently require inheritance or virtual dispatch.

Parallel execution must preserve the mathematical meaning of each operation. Backend-specific scheduling, intrinsics, and device management remain isolated from generic synthesis logic.

### 1.5 Data ownership and allocation

Every API must distinguish owned data from borrowed views and document the lifetime of borrowed results.

Validated problem configuration is immutable during a synthesis run. Mutable algorithm state, caches, and temporary workspaces have explicit owners.

Repeated state–command computations reuse allocated storage where practical. APIs must permit caller-provided output buffers and workspaces rather than require allocation on every call.

Concurrent workers use separate mutable workspaces unless synchronization and shared ownership are explicitly defined.

### 1.6 Correctness and result semantics

Public APIs must distinguish valid mathematical outcomes, unresolved computations, and failures.

An unknown transition is not an empty transition. A sound partial winning domain is not a complete maximal result. Task completion is not an execution failure.

Abstractions, caches, and controllers must remain associated with the configuration that defines their meaning. Incompatible artifacts must not be combined silently.

Each module’s API specification must identify the mathematical contracts it implements and the checks required to validate its behavior.

## 2. Module responsibilities and dependencies

### 2.1 Module boundaries

The framework is organized into modules with explicit responsibilities. Public headers reside under `include/symbolic/`; implementation files reside under `src/` where required.

Application models, executable entry points, and hardware-specific implementations remain outside the generic public interface.

| Module | Responsibility |
|---|---|
| `core` | Foundational identifiers, numerical views, common result types, and configuration identity |
| `discretization` | Grid geometry, cell indexing, periodic normalization, state quantization, and boundary-ownership policies |
| `reachability` | Certified continuous reachable-set enclosures using the supported methods |
| `abstraction` | Conversion of reachable-set enclosures into symbolic successor descriptions |
| `transitions` | Transition-provider contracts, access to successor sets, containment queries, and optional caching |
| `specifications` | Safe and target predicates, cell labels, and finite-state automata |
| `synthesis` | Winning-domain computation, admissible-command selection, witness policies, and progress certificates |
| `controllers` | Synthesized policy representations and deployment-time controller execution |
| `execution` | Backend-neutral scheduling contracts, execution configuration, and cancellation mechanisms |
| `verification` | Independent checks of abstraction and controller properties |
| `io` | Configuration parsing, artifact serialization, and result export |

The following project directories provide concrete implementations and integration:

| Directory | Responsibility |
|---|---|
| `models/` | Application dynamics, disturbances, input alphabets, and declarations required by enclosure methods |
| `apps/` | Assemble models, specifications, algorithms, and backends into executable applications |
| `backends/cpu/` | CPU scheduling and optimized CPU kernels |
| `backends/cuda/` | Optional CUDA execution and device-specific kernels |
| `bindings/python/` | Optional Python interface over supported public operations |
| `tests/` | Unit, integration, numerical, and reference checks |
| `benchmarks/` | Reproducible performance measurements |

Generic model and input-alphabet requirements are defined by their consumers. Their concrete implementations belong in `models/`; shared input-enumeration utilities may be provided by the framework.

### 2.2 Separation of mathematical operations

The following boundaries must remain explicit:

- `reachability` computes an enclosure of physical successor states.
- `abstraction` converts that enclosure into a description of symbolic successors.
- `transitions` exposes the resulting transition relation to its consumers.
- `synthesis` uses transition queries to compute winning domains and controllers.

A transition provider may combine these operations internally to compute transitions on demand. This composition does not transfer their mathematical responsibilities to the synthesis algorithm.

The `reachability` module must not be confused with reachability controller synthesis: the former concerns continuous reachable-set enclosures; the latter belongs in `synthesis`.

The model defines physical behavior. The specification defines the desired behavior. Neither belongs inside a generic synthesis algorithm.

### 2.3 Dependency rules

Dependencies refer to public types, interfaces, and callable operations. They do not require inheritance or dynamic dispatch.

The following table identifies the principal permitted dependencies. It is not a requirement that every header include every listed module.

| Module or component | Permitted dependencies |
|---|---|
| `core` | Standard-library facilities and explicitly selected foundational dependencies |
| `discretization` | `core` |
| `reachability` | `core`, geometric types from `discretization`, and supplied model interfaces |
| `transitions` contracts and generic utilities | `core`; provider and set interfaces supplied through template parameters |
| `abstraction` | `core`, `discretization`, `reachability`, `transitions` contracts |
| `specifications` | `core`; geometric types from `discretization` where needed |
| `controllers` | `core`, `discretization`, `specifications`, and supplied input-decoding interfaces |
| `execution` contracts | `core` |
| `synthesis` | `core`, `transitions` contracts, `specifications`, policy types from `controllers`, and optional `execution` contracts |
| `verification` | Public interfaces of the components being checked |
| `io` | Public configuration and artifact types of the components being serialized |
| `apps` | Selected public modules, models, and backend implementations |

Dependencies must remain acyclic. In particular:

- `core` must not depend on higher-level modules.
- Transition-provider contracts must not depend on concrete enclosure implementations.
- `controllers` must not depend on synthesis algorithms or numerical enclosure computation.
- Computational modules must not depend on configuration parsers, command-line interfaces, or Python bindings.
- Generic modules must not depend on application names or concrete hardware backends.

A component may satisfy an interface through templates without introducing a dependency on the concrete implementation at the interface-definition level.

### 2.4 Composition of transition providers

The transition-provider interface is the principal boundary between abstraction and synthesis.

A concrete provider may obtain successors from:

- Previously stored transitions.
- An on-demand abstraction computation.
- A compact or factored representation.
- An adapter over another provider.

Concrete providers are assembled where their dependencies are available. For example, a provider using numerical enclosures may be implemented in `abstraction` while satisfying the interface defined by `transitions`.

Caching is an optional wrapper around a provider. The cache must preserve configuration identity and must not change transition semantics.

An automaton-product provider is an adapter combining a physical transition provider with an automaton and labeling interface. It may reside in a dedicated header such as `transitions/product_provider.hpp`, which explicitly depends on `specifications`. The foundational transition-provider headers do not acquire that dependency.

Synthesis algorithms depend on provider operations rather than on how successors are stored or computed.

### 2.5 Ownership of shared artifacts

Each artifact has one defining module. Other modules consume it through its public interface.

| Artifact | Defining module | Principal consumers |
|---|---|---|
| State, action, and memory identifiers | `core` | All modules |
| Closed boxes, grid metadata, and quantization policies | `discretization` | Enclosure computation, abstraction, specification construction, controller execution |
| Reachable-set enclosures | `reachability` | `abstraction`, `verification` |
| Successor-query interfaces | `transitions` | `synthesis`, product adapters, `verification` |
| Safe/target definitions, labels, and automata | `specifications` | `synthesis`, controller execution |
| Policy artifacts and policy lookup interfaces | `controllers` | `synthesis`, deployment, `io`, `verification` |
| Synthesis results and progress certificates | `synthesis` | Applications, `io`, `verification` |

A candidate winning-domain implementation is owned by `synthesis`. A transition query consumes only the required membership or containment interface; it must not depend on the concrete synthesis container.

Similarly, a deployed controller must own or retain the data needed for execution without borrowing temporary synthesis workspaces.

### 2.6 Backend integration

Backend-neutral interfaces describe the required work and its data dependencies. Concrete backends determine scheduling, vectorization, device execution, and transfers.

Backend-specific code may specialize model evaluation, enclosure computation, transition queries, or synthesis operations. Such specializations must satisfy the same public contracts as the CPU baseline.

Hardware-specific headers and dependencies must remain confined to the selected backend and its integration code. Building the CPU path must not require CUDA or Python.

Backend selection occurs in application assembly or another explicitly defined setup layer. Generic numerical and synthesis code must not inspect application names or perform hardware selection inside individual successor operations.

### 2.7 Independent implementation and integration

Each module specification must document:

- Public types and operations.
- Preconditions and mathematical guarantees.
- Data ownership, view lifetimes, and mutation rules.
- Error and unresolved-result semantics.
- Thread-safety and workspace requirements.
- Required dependencies and validation cases.

Contributors may implement modules independently once the shared interfaces they consume have been agreed upon.

Synthesis must be testable against small handwritten transition systems without requiring a numerical model. Enclosure methods must be testable without controller synthesis. Controller execution must be testable using a supplied policy artifact.

Applications are the composition point where independently implemented modules are connected into a complete workflow.

## 3. Shared types and API conventions

### 3.1 Modules

| Module | What it does |
|---|---|
| `core` | Shared identifiers, numeric views, errors, and results. |
| `discretization` | Encodes grid cells, quantizes states, and decodes commands. |
| `models` | Defines ordinary and certified dynamics-evaluation interfaces. |
| `reachability` | Computes conservative one-step reachable-set enclosures. |
| `abstraction` | Maps reachable-set enclosures to symbolic successor ranges. |
| `transitions` | Enumerates physical and automaton-product successors. |
| `sets` | Represents symbolic state sets and their operations. |
| `specifications` | Defines regions, labels, automata, and specification sets. |
| `synthesis` | Computes winning domains and constructs policies. |
| `controllers` | Stores policies and evaluates them on concrete observations. |

### 3.2 Header responsibilities

Each file is located under `include/symbolic/<module>/`.

| File | Module | What it does | Notes |
|---|---|---|---|
| `ids.hpp` | `core` | Defines state, command, and automaton identifiers. | State `0` denotes outside. |
| `views.hpp` | `core` | Defines numeric types and vector views. | Non-owning spans. |
| `error.hpp` | `core` | Defines error codes and diagnostics. | |
| `result.hpp` | `core` | Represents success or failure. | |
| `box.hpp` | `discretization` | Provides axis-aligned box views. | Non-owning bounds. |
| `uniform_grid.hpp` | `discretization` | Defines grid metadata, cell encoding, and bounds. | No per-cell storage. |
| `quantizer.hpp` | `discretization` | Maps concrete states to cell identifiers. | Periodicity and boundary ownership. |
| `command_set.hpp` | `discretization` | Stores Cartesian command axes and decodes identifiers. | Commands start at `1`. |
| `dynamics.hpp` | `models` | Defines the dynamics-evaluation concept. | Ordinary numerical evaluation. |
| `certified_dynamics.hpp` | `models` | Defines certified point-evaluation requirements. | Returns enclosing bounds. |
| `enclosure.hpp` | `reachability` | Defines the box-enclosure provider concept. | |
| `monotone.hpp` | `reachability` | Encloses images using monotone corner evaluations. | User-declared monotonicity. |
| `derivative_bounds.hpp` | `reachability` | Defines absolute Jacobian-bound views and providers. | User-supplied valid bounds. |
| `bounded_derivative.hpp` | `reachability` | Encloses images using centers and derivative bounds. | Conservative arithmetic required. |
| `box_successors.hpp` | `abstraction` | Maps enclosures to compact cell-index ranges. | Includes possible exits. |
| `successor_provider.hpp` | `transitions` | Defines the successor-cursor concept. | `start()` / `next()`. |
| `on_demand.hpp` | `transitions` | Computes compact successors when requested. | No full transition table. |
| `box_successor_cursor.hpp` | `transitions` | Enumerates compact physical successors. | Implements `SuccessorProvider`. |
| `product_state.hpp` | `transitions` | Encodes and decodes physical/automaton pairs. | Outside pairs collapse to `0`. |
| `product_provider.hpp` | `transitions` | Adds label-driven DFA updates to physical successors. | Wraps `SuccessorProvider`. |
| `product_initialization.hpp` | `transitions` | Constructs the initial product state. | Consumes the initial label once. |
| `explicit_predecessor.hpp` | `transitions` | Forwards to the synthesis header. | Compatibility include only. |
| `state_set.hpp` | `sets` | Defines exact state-set operations. | Representation-independent concept. |
| `packed_state_set.hpp` | `sets` | Stores membership in packed integer words. | Tracks universe compatibility. |
| `state_region.hpp` | `specifications` | Defines whole-cell region classification. | Contained, not contained, unresolved. |
| `region_set.hpp` | `specifications` | Builds sets from region classifications. | Exact or certified-subset mode. |
| `labeling.hpp` | `specifications` | Defines certified whole-cell labeling. | Reports nonuniformity or uncertainty. |
| `automaton.hpp` | `specifications` | Defines the task-automaton concept and dense DFA. | Finite, terminating tasks. |
| `product_specification.hpp` | `specifications` | Builds product admissibility and accepting targets. | |
| `predecessor.hpp` | `synthesis` | Defines the predecessor-computation concept. | Nonempty successors, all in target. |
| `command_witness.hpp` | `synthesis` | Defines winning-command lookup. | |
| `explicit_predecessor.hpp` | `synthesis` | Computes predecessors by successor traversal. | Canonical generic implementation. |
| `safety.hpp` | `synthesis` | Computes the safety winning domain. | Greatest fixed point. |
| `reachability.hpp` | `synthesis` | Computes the reachability winning domain. | Least fixed point. |
| `safety_controller.hpp` | `synthesis` | Constructs a safety policy. | Preserves the winning domain. |
| `reachability_controller.hpp` | `synthesis` | Constructs a reachability policy. | Commands decrease discovery rank. |
| `initial_domain.hpp` | `synthesis` | Extracts winning physical initial states. | Uses initialized DFA memory. |
| `policy.hpp` | `controllers` | Defines policy queries and decisions. | Command, target reached, or outside winning domain. |
| `dense_policy.hpp` | `controllers` | Stores a dense state-to-decision policy. | |
| `policy_builder.hpp` | `controllers` | Defines incremental policy construction. | |
| `dense_policy_builder.hpp` | `controllers` | Builds and finalizes dense policies. | Transfers owned storage. |
| `state_feedback_controller.hpp` | `controllers` | Quantizes, queries a policy, and decodes a command. | Safety and reachability execution. |
| `automaton_controller.hpp` | `controllers` | Executes product policies with DFA memory. | Memory updates commit on successful progress. |