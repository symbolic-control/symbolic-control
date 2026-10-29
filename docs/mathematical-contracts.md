# Mathematical contracts

## 1. Scope

This document defines the mathematical objects, assumptions, conventions,
and correctness obligations used by the symbolic-control framework.
It provides a common reference for implementation, validation, and
interpretation of results, complementing the capabilities specified in
[requirements.md](requirements.md).

The framework considers discrete-time dynamical systems with continuous
state spaces, finite control alphabets selected from the admissible
physical inputs, and bounded disturbances where applicable. The initial
applications are robot navigation and temperature regulation in a
circular building.


The contracts cover state partitioning and quantization, reachable-set
enclosures, symbolic transitions, safety and reachability synthesis,
finite-state automaton specifications, and controller concretization
and execution.

The supported reachability methods rely on user-supplied monotonicity
declarations or derivative bounds. The user is responsible for the
validity of these assumptions over their declared domains. The
framework is responsible for correctly applying the selected method
and preserving its guarantees throughout numerical computation,
symbolic synthesis, and controller execution.

All implementations, including alternative transition representations,
on-demand computation, and accelerated backends, must satisfy the
contracts applicable to their declared mathematical operations.
Any additional approximation or method-specific assumption must be
explicitly identified and justified.

Winning-domain and maximality claims are relative to the specified
symbolic abstraction, action alphabet, and objective. Such claims do
not automatically establish maximality for the underlying continuous
system.

Software interfaces, data structures, and execution strategies are
described in [architecture.md](architecture.md). Validation procedures
and performance measurements are described in
[validation-plan.md](validation-plan.md) and
[benchmark-protocol.md](benchmark-protocol.md), respectively.

Finally, we always refer to the [reference paper](../paper/42717210-s7467.pdf)
and the [report](../report/report.pdf) for more details.

## 2. Notation and Preliminary Assumptions

### 2.1 Notation

The framework considers a discrete-time, continuous-state system described by

```math
\boldsymbol{x}(t+1)=f\bigl(\boldsymbol{x}(t),\boldsymbol{u}(t),\boldsymbol{w}(t)\bigr),
\qquad t\in\mathbb{N},
```

where $\boldsymbol{u}(t)$ is the applied control input, and $\boldsymbol{w}(t)$ is the disturbance. Closed-loop dynamics result from connecting this system to a controller.
We adopt the following notation:

| Symbol | Meaning |
|---|---|
| $\mathcal{P}(\cdot)$ | The power set of a set |
| $\mathrm{cl}(\cdot)$ | The (topological) closure of a set |
| $n_X$ | Dimension of the state space of the system |
| $n_U$ | Dimension of the command space of the system |
| $n_W$ | Dimension of the perturbation space of the system |
| $\mathbb{X}\subset \mathbb{R}^{n_X}$ | Modeled state domain in canonical coordinates; the physical domain is compact with periodic endpoints identified |
| $\mathbb{U}\subset \mathbb{R}^{n_U}$ | Command space of the system, assumed to be a finite set $\left\{\boldsymbol{u}_1,\cdots,\boldsymbol{u}_\ell\right\}$ |
| $\mathbb{W}\subset \mathbb{R}^{n_W}$ | Perturbation space of the system, assumed to be (topologically) compact |
| $\boldsymbol{x}(t)\in \mathbb{R}^{n_X}$ | State of the system at time step $t$ |
| $\boldsymbol{u}(t)\in \mathbb{U}$ | Command to be received by the system at time step $t$ |
| $\boldsymbol{w}(t)\in \mathbb{W}$ | Perturbation to which the system might be subject at time step $t$ |
| $f:\mathcal{D}_f\times \mathbb{U}\times \mathbb{W}\longrightarrow \mathbb{R}^{n_X}$ | The concrete transition function |
| $\Xi$ | The set $\left\{0,\cdots,m\right\}$ of symbolic states |
| $q: \mathbb{R}^{n_X} \longrightarrow \Xi$ | The abstraction interface |
| $\Sigma$ | The set $\left\{1,\cdots,\ell\right\}$ of symbolic commands |
| $p: \Sigma \longrightarrow \mathbb{U}$ | The concretization interface |
| $g: \Xi\times\Sigma \longrightarrow \mathcal{P}(\Xi)$ | The abstract transition function |
| $\xi(t)\in \Xi$ | The abstract state at time step $t$ |
| $\psi(t)$ | The internal control variable at time step $t$ |
| $\Psi$ | The set of possible states of the internal control variable |
| $\mathcal{T}_{\mathrm{symb}}\left(\xi_0\right)$ | The set of generated abstract trajectories starting from the abstract state $\xi_0$ |
| $\mathcal{T}_{\mathrm{conc}}\left(x_0\right)$ | The set of generated concrete trajectories starting from the concrete state $x_0$ |
| $\tilde{\xi}(t)=(\xi(t),\psi(t))\in\Xi\times\Psi$ | The extended abstract state at time step $t$ |

The state, command and perturbation spaces are nonempty. The domain $\mathcal{D}_f\subseteq\mathbb{R}^{n_X}$ contains every closed source cell used for enclosure computations, including coordinate representatives at periodic endpoints. No evolution outside this validity domain is required. A disturbance-free model may use $\mathbb{W}=\{\boldsymbol{0}\}$.

Disturbances are modeled as arbitrary elements of $\mathbb{W}$. The controller selects its input without knowledge of the current disturbance realization, and correctness guarantees must hold for every disturbance sequence taking values in $\mathbb{W}$. No probability distribution is assumed.

The notation $\mathcal{T}_{\mathrm{conc}}(x_0)$ and $\mathcal{T}_{\mathrm{symb}}(\xi_0)$ refers to closed-loop trajectories for a fixed system, controller, and controller-memory initialization rule. These dependencies are omitted when clear from context. Each trajectory set includes all evolutions permitted by the disturbance model or abstract transition relation, respectively.

The abstraction interface is more concretely defined as:

```math
\forall \boldsymbol{x}\in \mathbb{X},\ \forall\xi\in\{1,\ldots,m\},\quad q(\boldsymbol{x}) = \xi \Longleftrightarrow \boldsymbol{x}\in \mathbb{X}_\xi.
```

where $\left(\mathbb{X}_\xi\right)_{1\leq \xi\leq m}$ is the adopted partition of $\mathbb{X}$ and, in the absence of periodic coordinates, $\mathbb{X}_0 = \mathbb{R}^{n_X}\setminus \mathbb{X}$. For periodic coordinates, normalization is applied first, as specified in Section 3.3.

Likewise, an explicit definition of the concretization interface is as follows:

```math
\forall \sigma \in \Sigma,\quad p(\sigma) = \boldsymbol{u}_\sigma.
```

Vector inequalities are interpreted componentwise. All mathematical
definitions use exact quantities; numerical implementations must satisfy
the numerical soundness contract.

### 2.2 Preliminary Assumptions

**Well-defined dynamics.**

For every $(\boldsymbol{x},\boldsymbol{u},\boldsymbol{w})\in\mathcal{D}_f\times\mathbb{U}\times\mathbb{W}$, $f(\boldsymbol{x},\boldsymbol{u},\boldsymbol{w})$ exists and is uniquely defined. Its value may lie outside $\mathbb{X}$.

**State and perturbation spaces as hyperrectangles.**

The disturbance set is a Cartesian product of closed intervals, including degenerate intervals. For systems without periodic coordinates, the modeled state domain is also a Cartesian product of closed intervals. There exist vectors $\underline{\boldsymbol{x}},\overline{\boldsymbol{x}}\in \mathbb{R}^{n_X}$ and $\underline{\boldsymbol{w}},\overline{\boldsymbol{w}}\in \mathbb{R}^{n_W}$ such that

```math
\mathbb{X} = \left[\underline{\boldsymbol{x}},\overline{\boldsymbol{x}}\right] = \prod_{i=1}^{n_X} \left[\underline{x}_i, \overline{x}_i\right],
\qquad \mathbb{W} = \left[\underline{\boldsymbol{w}},\overline{\boldsymbol{w}}\right] = \prod_{i=1}^{n_W} \left[\underline{w}_i, \overline{w}_i\right].
```

For periodic state coordinates, the canonical intervals are half-open as specified in Section 3.3. Compactness refers to the physical domain with periodic endpoints identified, rather than its half-open coordinate representation.

**Disturbance and information assumptions.**

Disturbances belong to $\mathbb{W}$, and guarantees cover every admissible disturbance sequence. The controller selects its input without observing the current disturbance. For the initial framework, assume the current symbolic state $q(\boldsymbol{x}(t))$ is available correctly; measurement uncertainty would require an additional contract.

**Supported system properties.**

The user supplies either the monotonicity information or derivative bounds required by the selected enclosure method. These declarations must hold throughout their stated validity domains. Their precise mathematical conditions belong in the reachability contracts.

**Division of responsibility.**

The user is responsible for the truth of those declarations. The framework validates their structure and compatibility - dimensions, bound ordering, required data - and computes sound results conditional on their validity.

**Discrete-time interpretation.**

Guarantees concern the supplied discrete-time dynamics. If these originate from a continuous-time model, the sampling and input-holding conventions must be specified. Safety between sampling instants requires a separate justification.

## 3. Discretization and abstraction interfaces

### 3.1 State-space partition

The modeled state domain $\mathbb{X}$ is partitioned into a finite family of cells

```math
\left(\mathbb{X}_\xi\right)_{\xi=1}^{m},
```

satisfying:

**Nonemptiness:**

```math
\forall \xi\in\{1,\ldots,m\},\qquad \mathbb{X}_\xi\neq\varnothing.
```

**Coverage:**

```math
\bigcup_{\xi=1}^{m}\mathbb{X}_\xi=\mathbb{X}.
```

**Disjointness:**

```math
\forall \xi\neq\xi',\qquad
  \mathbb{X}_\xi\cap\mathbb{X}_{\xi'}=\varnothing.
```

Consequently, every state in $\mathbb{X}$ belongs to exactly one cell. Cell-boundary ownership must be explicitly specified and applied consistently.

Each symbolic state $\xi\in\{1,\ldots,m\}$ represents the entire cell $\mathbb{X}_\xi$. A representative point, such as its center, does not replace the cell when establishing reachability or controller correctness.

For systems without periodic coordinates, the outside-domain region is represented separately by

```math
\mathbb{X}_0=\mathbb{R}^{n_X}\setminus\mathbb{X},
```

with the treatment of periodic coordinates specified below.

For each problem instance, the partition is fixed before abstraction and synthesis. In competition instances, it must satisfy the prescribed discretization rules. Alternative abstraction techniques and internal representations must preserve the meaning of the original cells.

Internal subdivisions may be used to compute reachable-set enclosures, provided their results cover the entire original cell for each evaluated command. Such subdivisions do not introduce independently controlled symbolic states.

### 3.2 Uniform grid construction and state quantization

For a system with only nonperiodic coordinates, consider the modeled domain

```math
\mathbb{X}=\prod_{i=1}^{n_X}\left[\underline{x}_i,\overline{x}_i\right],
\qquad \underline{x}_i<\overline{x}_i.
```

Each coordinate interval is divided uniformly into $N_i\geq1$ subintervals. The number of cells is therefore

```math
m=\prod_{i=1}^{n_X}N_i.
```

For each coordinate $i$, define the grid boundaries

```math
x_i^{(j)}
=\underline{x}_i+j\frac{\overline{x}_i-\underline{x}_i}{N_i},
\qquad j\in\{0,\ldots,N_i\}.
```

For the default boundary-ownership policy, define

```math
I_{i,j}=
\begin{cases}
\left[x_i^{(j-1)},x_i^{(j)}\right),&1\leq j<N_i,\\
\left[x_i^{(N_i-1)},x_i^{(N_i)}\right],&j=N_i.
\end{cases}
```

Under this default policy, an internal boundary belongs to the interval above it, while the upper endpoint of the modeled domain belongs to the final interval. The robot uses the specification-aware exception defined below; the thermal application retains this default policy.

A tuple

```math
\boldsymbol{j}=(j_1,\ldots,j_{n_X}),
\qquad j_i\in\{1,\ldots,N_i\},
```

identifies the default cell

```math
\mathbb{X}^{0}_{\operatorname{enc}(\boldsymbol{j})}
=\prod_{i=1}^{n_X}I_{i,j_i}.
```

Cells are enumerated in column-major order (the first coordinate varies fastest), using

```math
\operatorname{enc}(\boldsymbol{j})
=1+\sum_{i=1}^{n_X}(j_i-1)
\prod_{k=1}^{i-1}N_k,
```

where an empty product equals $1$. This defines a bijection between cell-coordinate tuples and symbolic identifiers $\{1,\ldots,m\}$.

For $\boldsymbol{x}\in\mathbb{X}$, define

```math
j_i(\boldsymbol{x})
=
1+\min\left\{
N_i-1,\,
\left\lfloor
\frac{x_i-\underline{x}_i}
{(\overline{x}_i-\underline{x}_i)/N_i}
\right\rfloor
\right\}.
```

The default abstraction interface is then

```math
q_0(\boldsymbol{x})=
\begin{cases}
\operatorname{enc}\bigl(j_1(\boldsymbol{x}),\ldots,j_{n_X}(\boldsymbol{x})\bigr),
&\boldsymbol{x}\in\mathbb{X},\\
0,&\boldsymbol{x}\notin\mathbb{X}.
\end{cases}
```

Domain membership must be checked before applying the coordinate formula. Out-of-domain states must not be clamped into valid cells.

Unless the specification-aware exception below applies, set $q=q_0$ and $\mathbb{X}_\xi=\mathbb{X}^0_\xi$.

For reachability computations, the closed box associated with a cell is

```math
C_{\boldsymbol{j}}
=\mathrm{cl}\left(\mathbb{X}_{\operatorname{enc}(\boldsymbol{j})}\right)
=\prod_{i=1}^{n_X}
\left[x_i^{(j_i-1)},x_i^{(j_i)}\right].
```

These closed boxes may overlap at their boundaries. Any reachable-set enclosure computed from $C_{\boldsymbol{j}}$ must cover the evolution of every point in that box under the evaluated command and every admissible disturbance.

**Specification-aware ownership of robot boundaries.**

The robot preserves the closed region predicates of the reference specification. A grid-boundary point is assigned to a neighboring cell whose interior has the same concrete label. Grid coordinates, cell counts, and closed source boxes remain unchanged.

For each ordinary cell, write $C_\xi=C_{\operatorname{dec}_X(\xi)}$, let $\boldsymbol{c}_\xi$ be its center, and let $\lambda_\xi=\mathcal{L}_{\mathrm{conc}}(\boldsymbol{c}_\xi)$. The region definitions must establish that this label is constant throughout the open box interior; evaluating its center alone is not a proof.

For a normalized point $\boldsymbol{z}=\nu(\boldsymbol{x})\in\mathbb{X}$, define the eligible neighboring cells

```math
\Gamma(\boldsymbol{z})
=
\left\{
\xi\in\{1,\ldots,m\}
\;\middle|\;
\boldsymbol{z}\in\nu(C_\xi),\quad
\lambda_\xi=\mathcal{L}_{\mathrm{conc}}(\boldsymbol{z})
\right\}.
```

Use the deterministic ownership rule

```math
q(\boldsymbol{x})=
\begin{cases}
0,&\nu(\boldsymbol{x})\notin\mathbb{X},\\
q_0(\boldsymbol{z}),&q_0(\boldsymbol{z})\in\Gamma(\boldsymbol{z}),\\
\min\Gamma(\boldsymbol{z}),&q_0(\boldsymbol{z})\notin\Gamma(\boldsymbol{z}).
\end{cases}
```

The final cells are $\mathbb{X}_\xi=\{\boldsymbol{z}\in\mathbb{X}:q(\boldsymbol{z})=\xi\}$. Their boundaries need not factor into independent one-dimensional ownership rules. Their Euclidean closures remain $C_\xi$ because every open box interior retains its original owner.

The configuration must establish that $\Gamma(\boldsymbol{z})$ is nonempty for every in-domain point, including region faces and corners. If it is empty, the fixed grid and deterministic labeling are incompatible; this must be reported explicitly. The current robot regions are grid-aligned, mutually disjoint rectangles with labels independent of orientation, and admit this ownership rule. Periodic normalization precedes the rule.

Boundary ownership is part of the abstraction configuration and must be identical during synthesis, labeling, and deployment. Numerical classification must use certified comparisons; if a unique owner cannot be resolved, the observation must be reported as unresolved rather than assigned using an arbitrary tolerance.

For robot navigation, the grid resolutions are

```math
(N_1,N_2,N_3)=(100,100,30).
```

The periodic orientation coordinate follows the normalization and endpoint conventions of Section 3.3. The closed-box construction above uses closure in Euclidean coordinates, before periodic normalization.

For temperature regulation,

```math
N_i=n_d=10\quad\text{for every }i,
\qquad m=10^{n_X}.
```

In this case, the indexing formula simplifies to

```math
\operatorname{enc}(\boldsymbol{j})
=j_1+\sum_{i=2}^{n_X}(j_i-1)n_d^{i-1}.
```

### 3.3 Periodic coordinates

For each periodic coordinate $i$, let $L_i>0$ denote its period and choose a canonical interval

```math
[\underline{x}_i,\overline{x}_i),
\qquad \overline{x}_i=\underline{x}_i+L_i.
```

Values differing by an integer multiple of $L_i$ represent the same physical coordinate. Define the normalization map

```math
\nu_i(s)
=
\underline{x}_i+(s-\underline{x}_i)
-L_i\left\lfloor\frac{s-\underline{x}_i}{L_i}\right\rfloor.
```

It satisfies

```math
\nu_i(s)\in[\underline{x}_i,\overline{x}_i),
\qquad
\nu_i(s+kL_i)=\nu_i(s)
\quad\text{for every }k\in\mathbb{Z}.
```

For nonperiodic coordinates, set $\nu_i(s)=s$. Denote the resulting coordinatewise normalization by $\nu(\boldsymbol{x})$.

**Partition and quantization.**

A periodic coordinate is divided into $N_i$ uniform intervals using the grid boundaries of Section 3.2. For the default coordinate policy, all intervals, including the final one, are half-open:

```math
I_{i,j}=[x_i^{(j-1)},x_i^{(j)}),
\qquad j\in\{1,\ldots,N_i\}.
```

In particular, $\overline{x}_i$ is normalized to $\underline{x}_i$ and belongs to the first interval.

Domain membership and quantization are evaluated after normalization:

```math
q(\boldsymbol{x})=q\bigl(\nu(\boldsymbol{x})\bigr).
```

A periodic coordinate outside its canonical interval does not, by itself, constitute a domain exit. Violations of nonperiodic domain bounds remain domain exits.

For systems with periodic coordinates, the outside region introduced in [Section 3.1](#31-state-space-partition) is therefore interpreted as

```math
\mathbb{X}_0
=
\{\boldsymbol{x}\in\mathbb{R}^{n_X}:\nu(\boldsymbol{x})\notin\mathbb{X}\},
```

where $\mathbb{X}$ is expressed using canonical coordinate representatives.

**Dynamics and reachable sets.**

The supplied dynamics and specifications must respect the identification of equivalent periodic coordinates. Concrete successor states are interpreted through

```math
\nu\bigl(f(\boldsymbol{x},\boldsymbol{u},\boldsymbol{w})\bigr).
```

For a reachable-set enclosure $E$, periodic normalization must preserve every represented successor:

```math
\nu(E)=\{\nu(\boldsymbol{y}):\boldsymbol{y}\in E\}.
```

An implementation may over-approximate this set but must not omit any of its points.

An interval crossing a periodic boundary may become a union of intervals after normalization. Normalizing only its endpoints and treating the result as an ordinary interval is insufficient in general. An interval whose width is at least one full period covers the entire periodic coordinate.

**Robot navigation.**

The orientation coordinate has period $2\pi$, with canonical interval

```math
[-\pi,\pi).
```

Its normalization is

```math
\nu_\theta(\theta)
=
\theta-2\pi
\left\lfloor\frac{\theta+\pi}{2\pi}\right\rfloor.
```

Thus, $\pi$ and $-\pi$ have the same canonical representation, and crossing this angular boundary is not a domain exit.

The temperature-regulation application has no periodic state coordinates.

### 3.4 Outside-domain state and domain exits

Symbolic state $0$ represents an exit from the modeled domain after periodic normalization:

```math
q(\boldsymbol{x})=0
\quad\Longleftrightarrow\quad
\nu(\boldsymbol{x})\notin\mathbb{X}.
```

When no coordinates are periodic, $\nu$ is the identity.

**Preservation of possible exits.**

For every $\xi\in\{1,\ldots,m\}$ and $\sigma\in\Sigma$, the abstract transition relation must satisfy:

```math
\left[
\exists\,\boldsymbol{x}\in\mathbb{X}_\xi,\quad
\exists\,\boldsymbol{w}\in\mathbb{W}:
\nu\!\left(f(\boldsymbol{x},p(\sigma),\boldsymbol{w})\right)
\notin\mathbb{X}
\right]
\Longrightarrow
0\in g(\xi,\sigma).
```

Outside-domain successors must not be discarded or clamped into ordinary cells.

If the reachable-set enclosure used to construct transitions extends outside the domain after normalization, that possibility must be retained unless a sound refinement excludes it. Consequently, $0\in g(\xi,\sigma)$ indicates a possible exit in the abstraction, not necessarily an actual exit of the concrete system.

**Absorbing convention.**

The outside-domain state is absorbing:

```math
\forall\sigma\in\Sigma,\qquad g(0,\sigma)=\{0\}.
```

This convention records that an exit occurred. It does not describe subsequent physical evolution outside the modeled domain.

**Interpretation during synthesis and execution.**

State $0$ is excluded from safe and target sets. For automaton-based objectives requiring the system to remain within the modeled domain, it is treated as rejecting.

A command whose successor set contains $0$ cannot certify an obligation to remain within $\mathbb{X}$. For reachability objectives, this obligation applies until the target is reached; behavior after completion is specified separately.

If quantization returns $0$ during controller execution, the framework must report an explicit outside-domain status. Any fallback command requires a separately specified policy and guarantee.

State $0$ must remain distinct from an unknown transition, an empty successor set, and a numerical or computation error.

### 3.5 Symbolic commands and input concretization

The commands available to synthesis form a finite, nonempty set of distinct physical input vectors:

```math
\mathbb{U}
=
\{\boldsymbol{u}_1,\ldots,\boldsymbol{u}_\ell\}
\subseteq\mathbb{R}^{n_U}.
```

The corresponding symbolic command alphabet and concretization interface are:

```math
\Sigma=\{1,\ldots,\ell\},
\qquad
p:\Sigma\longrightarrow\mathbb{U},
\qquad
p(\sigma)=\boldsymbol{u}_\sigma.
```

The map $p$ is a bijection. The input set and its enumeration are fixed for each problem instance and must be used consistently during abstraction, synthesis, and execution.

A command may belong to $\Sigma$ without being suitable for a particular state or specification. Such restrictions are determined by synthesis, rather than by changing the meaning of $p$.

**Cartesian-product input sets.**

When input coordinates are selected independently, let the ordered values for coordinate $i$ be

```math
U_i=\{u_{i,1},\ldots,u_{i,M_i}\},
\qquad M_i\geq1.
```

Then

```math
\mathbb{U}=\prod_{i=1}^{n_U}U_i,
\qquad
\ell=\prod_{i=1}^{n_U}M_i.
```

For an input-coordinate tuple $\boldsymbol{k}=(k_1,\ldots,k_{n_U})$, with $1\leq k_i\leq M_i$, define

```math
\operatorname{enc}_U(\boldsymbol{k})
=
1+\sum_{i=1}^{n_U}(k_i-1)
\prod_{r=1}^{i-1}M_r.
```

The first coordinate varies fastest, and

```math
p\!\left(\operatorname{enc}_U(\boldsymbol{k})\right)
=
(u_{1,k_1},\ldots,u_{n_U,k_{n_U}}).
```

An empty product equals $1$. Input sets that are not Cartesian products may instead be specified by an explicit ordered enumeration.

**Application-specific input sets.**

For robot navigation, the input vector consists of translational and angular velocity:

```math
\boldsymbol{u}=(v,\omega),
\qquad
\mathbb{U}
=
\{0.25,0.625,1\}
\times
\{-1,-0.5,0,0.5,1\}.
```

The resulting alphabet contains $\ell=15$ commands, preserving the reference implementation's physical inputs.

For temperature regulation, each heater is independently commanded using

```math
U_i=\{0,0.3,0.6\},
\qquad
\mathbb{U}=\{0,0.3,0.6\}^{n_U},
\qquad
\ell=3^{n_U}.
```

These are exact mathematical values. Their numerical representation and application must satisfy the numerical soundness contract.

### 3.6 Indexing and representation consistency

The encoding functions defined in Sections 3.2 and 3.5 must admit inverse decoding functions on their respective valid index sets.

For every valid state-cell tuple $\boldsymbol{j}$ and ordinary symbolic state $\xi$,

```math
\operatorname{dec}_X(\operatorname{enc}(\boldsymbol{j}))
=\boldsymbol{j},
\qquad
\operatorname{enc}(\operatorname{dec}_X(\xi))
=\xi.
```

For Cartesian-product input sets, every valid input tuple $\boldsymbol{k}$ and symbolic command $\sigma$ must similarly satisfy

```math
\operatorname{dec}_U(\operatorname{enc}_U(\boldsymbol{k}))
=\boldsymbol{k},
\qquad
\operatorname{enc}_U(\operatorname{dec}_U(\sigma))
=\sigma.
```

State $0$ has no ordinary cell-coordinate tuple and must be handled separately.

**Independence from storage representation.**

The mathematical meaning of states, commands, and successor sets must be preserved across explicit, sparse, compressed, implicit, and on-demand representations, as well as across execution backends.

Internal indexing may differ from the mathematical enumeration, provided an unambiguous mapping is maintained. In particular, an internal zero-based array index must not be confused with the outside-domain state $0$.

Representation changes alone must not alter the logical transition relation. Alternative abstraction methods may produce different sound transition relations, but must identify the abstraction to which their synthesis results apply.

**Configuration consistency.**

Stored abstractions and controllers must be associated with the configuration defining their meaning, including the model, partition, periodic conventions, input enumeration, and specification.

Loading or combining artifacts with incompatible configurations must produce an explicit error. Identical state or command counts do not establish compatibility.

**Index validity and arithmetic.**

Index computations must preserve the exact integer formulas. The framework must detect invalid indices and overflow in cell counts, command counts, strides, and encoded identifiers before using an incorrect result.

If a representation cannot support the required index range, the framework must use a suitable representation or report an explicit limitation. Silent truncation, wraparound, and collisions between distinct identifiers are prohibited.

An implicit representation need not enumerate or allocate every state or command, provided it preserves their mathematical meaning and supports the operations required by the selected algorithms.

## 4. Reachable-set enclosures

### 4.1 Common enclosure contract

For every ordinary symbolic state $\xi\in\{1,\ldots,m\}$ and symbolic command $\sigma\in\Sigma$, consider the evolution of all states in the closure of $\mathbb{X}_\xi$ under the fixed physical input $p(\sigma)$ and every admissible disturbance.

By extension of $f$ to set arguments, define

```math
f\!\left(\mathrm{cl}(\mathbb{X}_\xi),p(\sigma),\mathbb{W}\right)
=
\left\{
f(\boldsymbol{x},p(\sigma),\boldsymbol{w})
\;\middle|\;
\boldsymbol{x}\in\mathrm{cl}(\mathbb{X}_\xi),\quad
\boldsymbol{w}\in\mathbb{W}
\right\}.
```

Here, $\mathrm{cl}(\mathbb{X}_\xi)$ denotes closure in Euclidean coordinates, before periodic normalization. The dynamics and the assumptions used by the selected enclosure method must be valid throughout this closed source box and the disturbance set.

**Soundness obligation.**

The framework must compute a reachable-set enclosure $\mathbb{Y}_{\xi,\sigma}\subseteq\mathbb{R}^{n_X}$ satisfying

```math
f\!\left(\mathrm{cl}(\mathbb{X}_\xi),p(\sigma),\mathbb{W}\right)
\subseteq \mathbb{Y}_{\xi,\sigma}.
```

This inclusion must hold for every state–command pair for which an enclosure is returned as certified.

The enclosure must cover all admissible source states and disturbances under the same command $p(\sigma)$. Evaluation at a cell center, a finite set of sample points, or sampled disturbances is insufficient unless accompanied by a justified bound covering the remaining possibilities.

**Conservatism and representation.**

The enclosure may contain points that are not concrete successors. Equality with the exact image is not required, nor is a smallest enclosure required.

The common contract does not prescribe the shape or storage representation of $\mathbb{Y}_{\xi,\sigma}$. A method may use a box, a union of boxes, or another representation, provided the inclusion above is preserved and the symbolic-successor construction can operate soundly on it.

The enclosure must not be clipped to $\mathbb{X}$: possible domain exits must remain represented in accordance with [Section 3.4](#34-outside-domain-state-and-domain-exits).

**Periodic coordinates.**

For periodic coordinates, the enclosure is interpreted after applying the normalization map of [Section 3.3](#33-periodic-coordinates). Soundness then gives

```math
\nu\!\left(
f\!\left(\mathrm{cl}(\mathbb{X}_\xi),p(\sigma),\mathbb{W}\right)
\right)
\subseteq
\nu(\mathbb{Y}_{\xi,\sigma}).
```

Any representation used for the normalized enclosure must contain the entire set $\nu(\mathbb{Y}_{\xi,\sigma})$. In particular, normalization must preserve successors across periodic boundaries.

**Failure semantics.**

If the framework cannot establish the required enclosure under the supplied assumptions and numerical contract, it must report an explicit failure or apply another justified enclosure method.

Failure, missing data, and an enclosure not yet computed must never be interpreted as an empty reachable set. Since the source cell and disturbance set are nonempty and the dynamics are well-defined, a certified enclosure is nonempty.

The conversion of $\mathbb{Y}_{\xi,\sigma}$ into the symbolic successor set $g(\xi,\sigma)$ is specified separately.

### 4.2 Monotonicity-based enclosures

This method applies when the dynamics are order-preserving with respect to the state and disturbance, under the componentwise order.

**Required assumptions.**

For the evaluated command $\sigma\in\Sigma$, the user declares that

```math
\left[
\boldsymbol{x}\leq\boldsymbol{x}'
\quad\text{and}\quad
\boldsymbol{w}\leq\boldsymbol{w}'
\right]
\Longrightarrow
f(\boldsymbol{x},p(\sigma),\boldsymbol{w})
\leq
f(\boldsymbol{x}',p(\sigma),\boldsymbol{w}')
```

for all states and disturbances in the declared validity domain.

That domain must contain the entire closed source cell and disturbance set used in the computation. The command $p(\sigma)$ remains fixed; monotonicity with respect to the command is not required.

For differentiable dynamics on a neighborhood of the relevant box, a sufficient condition is that every entry of the Jacobian matrices with respect to the state and disturbance is nonnegative throughout that box:

```math
\frac{\partial f_a}{\partial x_b}
(\boldsymbol{x},p(\sigma),\boldsymbol{w})\geq0,
\qquad
\frac{\partial f_a}{\partial w_c}
(\boldsymbol{x},p(\sigma),\boldsymbol{w})\geq0,
```

for every output coordinate $a$, state coordinate $b$, and disturbance coordinate $c$.

The framework trusts the supplied monotonicity declaration. It does not attempt to prove it through numerical sampling or derivative analysis.

**Enclosure construction.**

Write the closed source cell and disturbance set as

```math
\mathrm{cl}(\mathbb{X}_\xi)
=
[\underline{\boldsymbol{x}}_\xi,
 \overline{\boldsymbol{x}}_\xi],
\qquad
\mathbb{W}
=
[\underline{\boldsymbol{w}},
 \overline{\boldsymbol{w}}].
```

Define the extremal successors

```math
\underline{\boldsymbol{y}}_{\xi,\sigma}
=
f\!\left(
\underline{\boldsymbol{x}}_\xi,
p(\sigma),
\underline{\boldsymbol{w}}
\right),
```

```math
\overline{\boldsymbol{y}}_{\xi,\sigma}
=
f\!\left(
\overline{\boldsymbol{x}}_\xi,
p(\sigma),
\overline{\boldsymbol{w}}
\right).
```

The monotonicity-based enclosure is

```math
\mathbb{Y}_{\xi,\sigma}
=
[\underline{\boldsymbol{y}}_{\xi,\sigma},
 \overline{\boldsymbol{y}}_{\xi,\sigma}].
```

**Correctness guarantee.**

Every $\boldsymbol{x}\in\mathrm{cl}(\mathbb{X}_\xi)$ and $\boldsymbol{w}\in\mathbb{W}$ satisfies

```math
\underline{\boldsymbol{y}}_{\xi,\sigma}
\leq
f(\boldsymbol{x},p(\sigma),\boldsymbol{w})
\leq
\overline{\boldsymbol{y}}_{\xi,\sigma}.
```

Consequently,

```math
f\!\left(
\mathrm{cl}(\mathbb{X}_\xi),
p(\sigma),
\mathbb{W}
\right)
\subseteq \mathbb{Y}_{\xi,\sigma},
```

as required by [Section 4.1](#41-common-enclosure-contract).

In exact arithmetic, this construction gives the smallest axis-aligned closed box containing that image: both extremal successors belong to the image. The image itself need not fill the box.

**Numerical and periodic interpretation.**

Numerical evaluation must produce certified lower and upper bounds enclosing the exact extremal successors. Ordinary floating-point evaluations must not be assumed conservative without justification. Numerical rounding may therefore enlarge the returned box.

For periodic coordinates, the monotonicity assumption and extremal evaluations apply to the coordinate representation of $f$ before normalization. The resulting enclosure is then normalized according to [Section 3.3](#33-periodic-coordinates). A wrapped coordinate function must not be assumed order-preserving across its discontinuity.

**Applicability limits.**

A declaration of monotonicity under another ordering, or of coordinatewise decreasing or mixed monotonic behavior, does not justify the two-corner formula above without an additional construction and correctness argument.

If the required monotonicity declaration does not cover the evaluated cell and command, the framework must use another applicable certified method or report that this method is unavailable.

### 4.3 Derivative-bound-based enclosures

This method constructs a reachable-set enclosure from an evaluation at the center of the source and disturbance boxes, together with bounds on the variation of the dynamics.

**Required assumptions.**

For the evaluated command $\sigma\in\Sigma$, the dynamics are continuously differentiable with respect to the state and disturbance on a neighborhood of $\mathrm{cl}(\mathbb{X}_\xi)\times\mathbb{W}$.

The user supplies finite, componentwise nonnegative matrices

```math
D_x\in\mathbb{R}_{\geq0}^{n_X\times n_X},
\qquad
D_w\in\mathbb{R}_{\geq0}^{n_X\times n_W},
```

such that, throughout the relevant source and disturbance boxes,

```math
\left|
\frac{\partial f}{\partial\boldsymbol{x}}
(\boldsymbol{x},p(\sigma),\boldsymbol{w})
\right|
\leq D_x,
\qquad
\left|
\frac{\partial f}{\partial\boldsymbol{w}}
(\boldsymbol{x},p(\sigma),\boldsymbol{w})
\right|
\leq D_w.
```

Absolute values and inequalities are interpreted entrywise. These are bounds on the absolute magnitudes of the derivatives, not merely upper bounds on their signed values.

The bounds may depend on the command and the declared validity domain. This dependence is omitted from the notation. They must hold uniformly over the entire box used for the current computation; values sampled only at its center are insufficient.

The framework trusts these declarations and validates their dimensions, nonnegativity, finiteness, and compatibility with the declared domain. It does not numerically establish their validity.

**Centers and half-widths.**

Write

```math
\mathrm{cl}(\mathbb{X}_\xi)
=
[\underline{\boldsymbol{x}}_\xi,
 \overline{\boldsymbol{x}}_\xi],
\qquad
\mathbb{W}
=
[\underline{\boldsymbol{w}},
 \overline{\boldsymbol{w}}].
```

Define their centers and componentwise half-widths:

```math
\boldsymbol{x}^{*}
=
\frac{\underline{\boldsymbol{x}}_\xi+
      \overline{\boldsymbol{x}}_\xi}{2},
\qquad
\delta\boldsymbol{x}
=
\frac{\overline{\boldsymbol{x}}_\xi-
      \underline{\boldsymbol{x}}_\xi}{2},
```

```math
\boldsymbol{w}^{*}
=
\frac{\underline{\boldsymbol{w}}+
      \overline{\boldsymbol{w}}}{2},
\qquad
\delta\boldsymbol{w}
=
\frac{\overline{\boldsymbol{w}}-
      \underline{\boldsymbol{w}}}{2}.
```

**Enclosure construction.**

Evaluate the successor at the box centers and compute the variation bound:

```math
\boldsymbol{y}^{*}
=
f(\boldsymbol{x}^{*},p(\sigma),\boldsymbol{w}^{*}),
\qquad
\boldsymbol{r}
=
D_x\,\delta\boldsymbol{x}
+
D_w\,\delta\boldsymbol{w}.
```

The resulting enclosure is

```math
\mathbb{Y}_{\xi,\sigma}
=
[\boldsymbol{y}^{*}-\boldsymbol{r},
 \boldsymbol{y}^{*}+\boldsymbol{r}].
```

**Correctness guarantee.**

The derivative bounds and convexity of the source and disturbance boxes imply

```math
\left|
f(\boldsymbol{x},p(\sigma),\boldsymbol{w})
-
f(\boldsymbol{x}^{*},p(\sigma),\boldsymbol{w}^{*})
\right|
\leq
D_x|\boldsymbol{x}-\boldsymbol{x}^{*}|
+
D_w|\boldsymbol{w}-\boldsymbol{w}^{*}|
\leq
\boldsymbol{r}.
```

Consequently,

```math
f\!\left(
\mathrm{cl}(\mathbb{X}_\xi),
p(\sigma),
\mathbb{W}
\right)
\subseteq
\mathbb{Y}_{\xi,\sigma},
```

as required by [Section 4.1](#41-common-enclosure-contract).

This is a bound on the full nonlinear dynamics over the specified boxes. It is not an unbounded first-order approximation, and it does not require monotonicity. The resulting enclosure need not be the smallest axis-aligned box containing the exact image.

**Numerical and periodic interpretation.**

Numerical computation must conservatively account for errors in the center evaluation, half-widths, matrix products, and final interval endpoints. The supplied derivative bounds must not be rounded downward in a way that invalidates their meaning.

For periodic coordinates, differentiation and enclosure construction apply to the coordinate representation of $f$ before normalization. Derivative bounds must not be applied across a wrapping discontinuity. The resulting enclosure is normalized according to [Section 3.3](#33-periodic-coordinates).

If the supplied bounds do not cover the evaluated cell and command, the framework must use another applicable certified method or report that this method is unavailable.

### 4.4 Optional enclosure refinements

The framework may refine reachable-set enclosures while preserving the common soundness obligation of [Section 4.1](#41-common-enclosure-contract) and the fixed state partition of [Section 3.1](#31-state-space-partition).

These refinements are optional. They do not require additional methods to be implemented in the initial framework.

**Internal subdivision.**

Let $B_1,\ldots,B_K$ be nonempty closed boxes covering the original closed source cell:

```math
\mathrm{cl}(\mathbb{X}_\xi)
=
\bigcup_{k=1}^{K}B_k.
```

For one fixed command $\sigma$, suppose each subbox has a certified enclosure satisfying

```math
f(B_k,p(\sigma),\mathbb{W})
\subseteq
\mathbb{Y}_{\xi,\sigma}^{(k)}.
```

Then a valid enclosure of the original cell is

```math
\mathbb{Y}_{\xi,\sigma}
=
\bigcup_{k=1}^{K}\mathbb{Y}_{\xi,\sigma}^{(k)}.
```

Each subbox computation may use either supported enclosure method, provided its assumptions hold throughout that subbox and the disturbance set.

Subboxes are internal computational objects. They do not introduce new symbolic states or independently selectable commands. Every subbox must be covered under the same evaluated command $p(\sigma)$.

A simpler representation may replace the union only if it contains the entire union.

**Intersection of certified enclosures.**

Suppose several independently certified enclosures cover the same complete source-cell image under the same command:

```math
f\!\left(\mathrm{cl}(\mathbb{X}_\xi),p(\sigma),\mathbb{W}\right)
\subseteq
\mathbb{Y}_{\xi,\sigma}^{(r)}
\quad\text{for every }r\in\{1,\ldots,R\}.
```

Their intersection is also a valid enclosure:

```math
\mathbb{Y}_{\xi,\sigma}
=
\bigcap_{r=1}^{R}\mathbb{Y}_{\xi,\sigma}^{(r)}.
```

The enclosures must use the same coordinate representation and disturbance set. Intersecting enclosures computed for different source subboxes is not justified by this rule.

An empty intersection contradicts the assumptions of valid enclosures for a nonempty source image. It must be reported as an inconsistency, not interpreted as the absence of successors.

**Additional enclosure constructions.**

An alternative construction may be used only when its assumptions and soundness argument are documented and it satisfies [Section 4.1](#41-common-enclosure-contract) for the full original source cell and the evaluated command.

Such a construction must preserve the prescribed partition and physical input set. Sampling or empirical agreement alone does not establish the required inclusion.

Changes in enclosure construction must be identified when reporting results, since different sound enclosures may produce different symbolic transition relations and winning domains.

### 4.5 Numerical soundness and failure handling

The guarantees in Sections 4.1–4.4 are stated in exact arithmetic. Their numerical implementations must preserve the same set inclusions.

**Conservative numerical evaluation.**

Let $\widehat{\mathbb{Y}}_{\xi,\sigma}$ denote the set represented by the enclosure actually returned by the implementation. It must satisfy

```math
f\!\left(
\mathrm{cl}(\mathbb{X}_\xi),
p(\sigma),
\mathbb{W}
\right)
\subseteq
\widehat{\mathbb{Y}}_{\xi,\sigma}.
```

The hat distinguishes the numerical result only within this subsection. Elsewhere, $\mathbb{Y}_{\xi,\sigma}$ denotes the certified enclosure returned by the selected method.

For a box enclosure, computed lower endpoints must be conservative lower bounds and computed upper endpoints must be conservative upper bounds. Error control must cover the complete computation, including:

- Source-cell and disturbance bounds.
- Evaluation of the dynamics.
- Derivative bounds and matrix operations.
- Construction of enclosure endpoints.
- Periodic normalization and enclosure refinement.

Applying an arbitrary tolerance, or expanding only the final endpoints without bounding preceding errors, does not establish soundness.

The implementation may use outward-rounded interval arithmetic, justified analytical error bounds, exact arithmetic, or another documented procedure that establishes the required inclusion.

**Interpretation of numerical inputs.**

The model configuration must specify the mathematical meaning of its numerical parameters. In particular, it must distinguish exact intended values from rounded representations or bounded uncertainties.

Any discrepancy between an intended value and its numerical representation must be accounted for when it affects the enclosure guarantee.

For derivative bounds, the stored values must remain valid upper bounds on the absolute derivatives. For source and disturbance boxes, their numerical representations must not exclude points belonging to the sets defined by the problem.

**Periodic coordinates and domain exits.**

Numerical normalization must preserve every successor represented by the enclosure, including points at or near a periodic boundary.

If numerical uncertainty prevents a definite decision about a boundary crossing, the enclosure must retain all possible outcomes. An unresolved possibility of leaving the modeled domain must not be discarded.

The conventions of [Section 3.3](#33-periodic-coordinates) and [Section 3.4](#34-outside-domain-state-and-domain-exits) apply.

**Backend and compiler obligations.**

Every execution backend and compilation configuration used for certified results must preserve the numerical soundness argument.

Different backends may return different conservative enclosures; bitwise equality is not required. Any resulting difference in the symbolic abstraction must be identified when comparing synthesis results.

Compiler transformations, arithmetic modes, and mathematical-function implementations must be compatible with the error bounds or rounding guarantees on which certification relies.

**Failure handling.**

The computation must report an explicit failure when it cannot return a certified enclosure. Examples include:

- Missing assumptions or validity domains that do not cover the computation.
- Invalid dimensions, inconsistent bounds, or non-finite inputs where finite values are required.
- Undefined evaluations or numerical errors that invalidate the enclosure.
- Unsupported arithmetic behavior or insufficient resources.

An implementation may recover using another certified method or a coarser sound enclosure. Such recovery must preserve the same soundness obligation.

Failure and incomplete computation must never be represented as an empty successor set, a safe transition, or a successfully certified enclosure. A previously computed enclosure may be reused only if it remains valid for the same model, source cell, command, disturbance set, and numerical interpretation.

Each reported failure must identify the affected state–command pair, computation stage, and reason sufficiently to diagnose the problem.

## 5. Symbolic transition relation

For each ordinary symbolic state $\xi\in\{1,\ldots,m\}$ and command $\sigma\in\Sigma$, let $\mathbb{Y}_{\xi,\sigma}$ be a certified enclosure satisfying [Section 4.1](#41-common-enclosure-contract).

Define

```math
g(\xi,\sigma)
=
\left\{
\eta\in\{1,\ldots,m\}
\;\middle|\;
\nu(\mathbb{Y}_{\xi,\sigma})
\cap
\nu\!\left(\mathrm{cl}(\mathbb{X}_\eta)\right)
\neq\varnothing
\right\}
\cup
\begin{cases}
\{0\},
& \nu(\mathbb{Y}_{\xi,\sigma})\not\subseteq\mathbb{X},\\
\varnothing,
& \nu(\mathbb{Y}_{\xi,\sigma})\subseteq\mathbb{X}.
\end{cases}
```

Here, $\nu$ is the periodic normalization map of [Section 3.3](#33-periodic-coordinates), applied pointwise to sets. It is the identity when no coordinates are periodic.

Intersection with closed cells retains boundary contacts. At a periodic boundary, normalization of both the enclosure and the closed destination cells preserves the identification of equivalent coordinates.

The outside state is absorbing:

```math
\forall\sigma\in\Sigma,\qquad g(0,\sigma)=\{0\}.
```

The enclosure guarantee implies that every concrete successor is represented:

```math
\forall\boldsymbol{x}\in\mathbb{X}_\xi,\quad
\forall\boldsymbol{w}\in\mathbb{W},\qquad
q\!\left(f(\boldsymbol{x},p(\sigma),\boldsymbol{w})\right)
\in g(\xi,\sigma).
```

**Numerical successor construction.**

The equality above defines the reference relation for the selected enclosure. If a numerical intersection test cannot establish that an intersection is empty, the corresponding successor must be retained. Likewise, an unresolved possible domain exit must retain state $0$.

Such an implementation may therefore define a conservative relation $\widehat g$ satisfying

```math
g(\xi,\sigma)\subseteq\widehat g(\xi,\sigma)\subseteq\Xi,
\qquad
\widehat g(0,\sigma)=\{0\}.
```

This enlargement must be explicit and deterministic for the configured procedure. In Sections 6–8, $g$ denotes the fixed relation actually selected for synthesis, including any such numerical enlargement. Maximality and eager/on-demand equivalence refer to that selected relation. A deliberately retained conservative successor is distinct from an uncomputed transition.

Transitions may be computed eagerly or on demand, but must preserve the selected relation. An uncomputed transition is unknown; it is not an empty successor set.

## 6. Specifications and controller synthesis

### 6.1 Specification interpretation and controllable predecessor

**Concrete and symbolic specification sets.**

Let $\mathbb{S}\subseteq\mathbb{X}$ denote a concrete safe region and $\mathbb{T}\subseteq\mathbb{X}$ a concrete target region, when applicable.

Their symbolic counterparts are defined by full-cell inclusion:

```math
S
=
\left\{
\xi\in\{1,\ldots,m\}
\;\middle|\;
\mathbb{X}_\xi\subseteq\mathbb{S}
\right\},
```

```math
T
=
\left\{
\xi\in\{1,\ldots,m\}
\;\middle|\;
\mathbb{X}_\xi\subseteq\mathbb{T}
\right\}.
```

Consequently,

```math
q(\boldsymbol{x})\in S
\Longrightarrow
\nu(\boldsymbol{x})\in\mathbb{S},
\qquad
q(\boldsymbol{x})\in T
\Longrightarrow
\nu(\boldsymbol{x})\in\mathbb{T}.
```

Periodic coordinates are interpreted using the canonical representatives defined in [Section 3.3](#33-periodic-coordinates).

A cell must not be classified as safe or as a target solely because its center belongs to the corresponding region. Every point in the cell must satisfy the relevant membership condition.

When a specification boundary cuts through a cell, the cell is included only if full-cell inclusion holds. The prescribed partition is not refined to fit the specification.

The outside-domain state $0$ belongs to neither $S$ nor $T$.

**Specification semantics.**

Safety requires the state to belong to $S$ at every discrete time step, including the initial state.

Reachability requires the state to enter $T$ after finitely many discrete time steps, possibly at time zero.

For reachability subject to a safety constraint, the state must remain in $S$ until and including target arrival. The effective target is therefore $T\cap S$. Behavior after target arrival is specified separately.

**Controllable predecessor.**

For any set $A\subseteq\Xi$, define

```math
\mathsf{Pre}(A)
=
\left\{
\xi\in\Xi
\;\middle|\;
\exists\sigma\in\Sigma:
g(\xi,\sigma)\neq\varnothing
\ \land\quad
g(\xi,\sigma)\subseteq A
\right\}.
```

Thus, $\xi\in\mathsf{Pre}(A)$ means that at least one command guarantees that every possible next symbolic state belongs to $A$.

The command is selected before the successor is realized. The same selected command must satisfy the condition for all its possible successors.

The nonemptiness condition prevents an empty successor set from satisfying the inclusion vacuously. An uncomputed or failed transition must not be treated as empty.

For a fixed transition relation, the predecessor operator is monotone:

```math
A\subseteq B
\Longrightarrow
\mathsf{Pre}(A)\subseteq\mathsf{Pre}(B).
```

**Certification and interpretation.**

A state may be certified as belonging to $\mathsf{Pre}(A)$ only when a command has been identified and all its successors have been established to lie in $A$. Exhaustive enumeration is not required if an equivalent sound set operation establishes this condition.

An unresolved computation must remain distinct from a proven negative result. Establishing that a state does not belong to $\mathsf{Pre}(A)$ requires ruling out every command.

The specification sets and predecessor operator above define the symbolic synthesis problem. Subsequent maximality claims are relative to these sets and the selected transition relation; they do not establish maximality for the underlying concrete system.

### 6.2 Safety controller synthesis

**Objective.**

For the symbolic safe set $S$, the controller must guarantee

```math
\forall t\in\mathbb{N}_0,\qquad \xi(t)\in S
```

for every trajectory starting in the returned winning domain.

**Winning domain.**

Define the decreasing sequence

```math
R_0=S,
\qquad
R_{k+1}=S\cap\mathsf{Pre}(R_k).
```

Because $\Xi$ is finite, the sequence stabilizes. Its stabilized value $R^\ast$ satisfies

```math
R^\ast=S\cap\mathsf{Pre}(R^\ast).
```

The set $R^\ast$ is the greatest controlled-invariant subset of $S$: for every $A\subseteq S$,

```math
A\subseteq\mathsf{Pre}(A)
\Longrightarrow
A\subseteq R^\ast.
```

The framework must return this maximal domain when reporting a complete safety-synthesis result. The equations specify the required result, not a mandatory implementation strategy.

**Controller obligation.**

For every $\xi\in R^\ast$, define

```math
H(\xi)
=
\left\{
\sigma\in\Sigma
\;\middle|\;
\varnothing\neq g(\xi,\sigma)\subseteq R^\ast
\right\}.
```

The set $H(\xi)$ is nonempty. A deterministic controller $h$ must satisfy

```math
\forall\xi\in R^\ast,\qquad h(\xi)\in H(\xi).
```

A controller offering multiple commands must offer a nonempty subset of $H(\xi)$. Every offered command must preserve the guarantee, regardless of which one is selected.

These conditions ensure that every controlled trajectory starting in $R^\ast$ remains in $R^\ast$ and therefore in $S$ indefinitely.

**Incomplete computation.**

An intermediate set $R_k$ is generally an over-approximation of $R^\ast$ and must not be reported as a certified safety domain merely because the iteration has not finished.

A partial result may certify a subset $A\subseteq S$ only if a controller establishes

```math
\forall\xi\in A,\qquad
\varnothing\neq g(\xi,h(\xi))\subseteq A.
```

Such a result must be identified as sound but not necessarily maximal. An empty maximal winning domain is a valid synthesis result, not a computation failure.

### 6.3 Reachability controller synthesis

**Objective.**

The controller must guarantee that every controlled trajectory reaches the target after finitely many transitions:

```math
\exists t\in\mathbb{N}_0,\qquad \xi(t)\in T.
```

To express both unconstrained and safety-constrained reachability, define the admissible set $D$ and effective target $T_D$ by

```math
D=
\begin{cases}
\Xi\setminus\{0\}, & \text{without an additional safety constraint},\\
S, & \text{with a safety constraint},
\end{cases}
\qquad
T_D=T\cap D.
```

The trajectory must remain in $D$ until and including target arrival. The reachability objective imposes no subsequent obligation unless one is specified separately.

**Winning domain.**

Define the increasing sequence

```math
R_0=T_D,
\qquad
R_{k+1}
=
R_k\cup\left(D\cap\mathsf{Pre}(R_k)\right).
```

Its stabilized value $R^\dagger$ is the maximal set of states from which a controller can guarantee finite-time arrival in $T_D$ while respecting $D$.

Equivalently, $R^\dagger$ is the least fixed point of

```math
A\longmapsto T_D\cup\left(D\cap\mathsf{Pre}(A)\right).
```

The framework must return this domain when reporting a complete reachability-synthesis result.

**Progress and controller obligation.**

For $\xi\in R^\dagger$, define its rank

```math
\rho(\xi)=\min\{k\in\mathbb{N}_0:\xi\in R_k\}.
```

Thus, $\rho(\xi)=0$ exactly on $T_D$.

For every $\xi\in R^\dagger\setminus T_D$, define

```math
H(\xi)
=
\left\{
\sigma\in\Sigma
\;\middle|\;
\varnothing\neq g(\xi,\sigma)\subseteq R^\dagger
\ \land\quad
\forall\eta\in g(\xi,\sigma),\quad
\rho(\eta)<\rho(\xi)
\right\}.
```

The controller must select a command in $H(\xi)$ at every winning nontarget state. A controller offering multiple commands must offer a nonempty subset of $H(\xi)$.

Strict rank decrease guarantees target arrival within at most $\rho(\xi_0)$ transitions from an initial state $\xi_0$. Remaining inside $R^\dagger$ alone is insufficient to establish reachability.

An implementation may use another well-founded progress certificate if it establishes the same finite-time guarantee.

**Target arrival and incomplete computation.**

A state initially in $T_D$ already satisfies the objective. No further command is required by this contract. Holding the target, continuing safely, or beginning another task requires a separately specified policy.

Each fully certified iteration set $R_k$, together with its progress-preserving controller, is a sound partial winning domain. If computation stops before completeness is established, the result must be marked incomplete and must not claim maximality.

### 6.4 Automaton-based specifications

**Supported objective and labeling.**

This contract covers finite-task specifications represented by a deterministic finite-state automaton

```math
\mathcal{A}=(\Psi,\psi_{\mathrm{init}},\Psi_f,L,\delta),
```

where $\Psi$ is the finite memory-state set, $\psi_{\mathrm{init}}$ the initial memory state, $\Psi_f$ the accepting-state set, $L$ the label alphabet, and

```math
\delta:\Psi\times L\longrightarrow\Psi
```

the automaton transition function.

Acceptance means reaching $\Psi_f$ after consuming a finite prefix of the state labels. This contract does not cover infinite-run acceptance conditions such as Büchi or parity objectives.

Let $\mathcal{L}_{\mathrm{conc}}:\mathbb{X}\to L$ specify the concrete labeling. A deterministic symbolic labeling $\mathcal{L}$ must satisfy

```math
\forall\xi\in\{1,\ldots,m\},\quad
\forall\boldsymbol{x}\in\mathbb{X}_\xi,\qquad
\mathcal{L}(\xi)=\mathcal{L}_{\mathrm{conc}}(\boldsymbol{x}).
```

Thus, each cell must have a consistent label under the declared boundary conventions. Center sampling alone does not establish this condition.

If a cell contains different concrete labels, the deterministic-label construction is unavailable unless a separately justified treatment of label uncertainty is supplied. The framework must not silently select one label.

**Memory-update timing.**

The controller consumes the current state label before selecting a command:

```math
\psi(-1)=\psi_{\mathrm{init}},
\qquad
\psi(t)=h_1(\psi(t-1),\xi(t)),
```

```math
h_1(\psi,\xi)=\delta(\psi,\mathcal{L}(\xi)).
```

Provided $\xi(t)$ belongs to the prescribed admissible set $D$, $\psi(t)\in\Psi_f$ signifies completion. A violation of $D$ takes precedence over acceptance. Otherwise, when action is required,

```math
\sigma(t)=h_2(\psi(t),\xi(t)).
```

The initial state label is therefore consumed at time zero, before any physical transition.

**Product transition relation.**

Use the extended state

```math
\tilde\xi=(\xi,\psi)\in\Xi\times\Psi,
```

where $\psi$ is the memory state after consuming the label of $\xi$.

Extend the automaton with a nonaccepting absorbing rejection state $\psi_{\mathrm{rej}}$ if necessary, and define

```math
h_1(\psi,0)=\psi_{\mathrm{rej}}.
```

For all product states, the product transition relation is

```math
\tilde g((\xi,\psi),\sigma)
=
\left\{
(\eta,h_1(\psi,\eta))
\;\middle|\;
\eta\in g(\xi,\sigma)
\right\}.
```

The extension also satisfies $h_1(\psi_{\mathrm{rej}},\xi)=\psi_{\mathrm{rej}}$ for every ordinary state. Thus $(0,\psi_{\mathrm{rej}})$ is absorbing, and other pairs with physical component $0$ lead to it. All such pairs are rejecting and excluded from the admissible product domain.

**Winning domain and controller.**

Let $D\subseteq\Xi\setminus\{0\}$ denote the permitted physical symbolic states before completion. Define

```math
\tilde D=D\times\Psi,
\qquad
\tilde T=D\times\Psi_f.
```

Apply the reachability contract of [Section 6.3](#63-reachability-controller-synthesis) to $\tilde g$, with admissible set $\tilde D$ and target $\tilde T$.

The resulting product winning domain $\tilde R^\dagger$ must be maximal for this product problem. At every winning nonaccepting product state, $h_2$ must select a command satisfying the product reachability progress condition.

For the prescribed initial memory state, the initial symbolic winning domain is

```math
Q_0
=
\left\{
\xi\in D
\;\middle|\;
\left(\xi,h_1(\psi_{\mathrm{init}},\xi)\right)
\in\tilde R^\dagger
\right\}.
```

For every $\xi_0\in Q_0$, every controlled trajectory must reach an accepting memory state in finite time while respecting $D$ until completion.

Membership of some pair $(\xi,\psi)$ in the product winning domain does not establish that $\xi\in Q_0$; the prescribed initialization must be used.

**Certification.**

Partial product results follow the incomplete-computation rules of Section 6.3. Acceptance, rejection, an initial state outside the winning domain, and computation failure must be reported as distinct outcomes.

The labeling, initialization, product dynamics, and execution order must agree. Changing when a label is consumed changes the product problem and requires corresponding changes throughout synthesis and execution.

## 7. Controller concretization and execution

### 7.1 State observation and input application

At each discrete time step, the controller receives the current concrete state and computes

```math
\xi(t)=q(\boldsymbol{x}(t)).
```

Quantization must apply the periodic normalization and boundary-ownership conventions used during abstraction and synthesis. In particular, the robot's boundary assignment must preserve the concrete specification labels required by [Section 6.4](#64-automaton-based-specifications).

For a static symbolic controller $h$, the applied physical input is

```math
\boldsymbol{u}(t)=p\!\left(h(q(\boldsymbol{x}(t)))\right).
```

The selected command must satisfy the corresponding safety or reachability controller obligation.

This contract assumes that the current symbolic state is determined correctly. Measurement uncertainty, observation delays, and actuator errors require additional modeling and guarantees; they must not be silently ignored when present.

### 7.2 Controller memory and execution order

For an automaton-based controller, initialize

```math
\psi(-1)=\psi_{\mathrm{init}}.
```

At time $t$, execution follows this order:

1. Normalize and quantize the observed state.
2. Check that the state is inside the modeled domain and the task's admissible set $D$. An admissibility violation takes precedence over acceptance.
3. Update controller memory using the current state label.
4. Check for rejection or task completion.
5. If further action is required, check membership in the certified winning domain and select a permitted command.
6. Convert the symbolic command into its physical input and apply it.

The memory update and input selection are

```math
\psi(t)=h_1(\psi(t-1),q(\boldsymbol{x}(t))),
```

```math
\boldsymbol{u}(t)
=
p\!\left(
h_2(\psi(t),q(\boldsymbol{x}(t)))
\right),
```

where the second equation applies only when the task is incomplete and the controller is defined.

Each observed state label is consumed exactly once. The initial label is consumed before the first input is applied.

Execution must use the same memory initialization, label interpretation, and update order as synthesis.

### 7.3 Transfer of symbolic guarantees

Assume that:

- The supplied model and its declared assumptions are valid.
- The abstraction satisfies the successor-inclusion guarantee of [Section 5](#5-symbolic-transition-relation).
- Quantization, labeling, and input concretization satisfy [Section 3](#3-discretization-and-abstraction-interfaces) and Section 6.
- The applied commands satisfy the relevant synthesis contract.
- The initial state, including initialized controller memory when applicable, belongs to the certified winning domain.

Then every concrete transition generated by the controller satisfies

```math
q(\boldsymbol{x}(t+1))
\in
g\!\left(q(\boldsymbol{x}(t)),\sigma(t)\right).
```

Consequently, the quantized concrete behavior is admitted by the controlled symbolic system. With $q$ applied pointwise to trajectories,

```math
q\!\left(\mathcal{T}_{\mathrm{conc}}(\boldsymbol{x}_0)\right)
\subseteq
\mathcal{T}_{\mathrm{symb}}(q(\boldsymbol{x}_0)).
```

For terminating tasks, this inclusion is interpreted on trajectory prefixes up to completion. It does not require the controller to issue commands after termination.

The symbolic guarantees therefore imply:

- **Safety:** every concrete state remains in the concrete safe region at every discrete time step.
- **Reachability:** every concrete trajectory reaches the concrete target in finite time, while respecting any prescribed safety constraint until arrival.
- **Automaton specifications:** every concrete label sequence reaches acceptance under the declared finite-task semantics.

These guarantees are conditional on the model and assumptions. They do not establish continuous-time safety between sampling instants without an additional argument.

### 7.4 Completion and exceptional outcomes

Controller execution must distinguish:

- A valid command ready to apply.
- Successful task completion.
- An outside-domain state.
- A violation of the task's admissible set.
- A state outside the certified winning domain.
- An automaton rejection.
- An invalid observation or computation failure.

A state outside a certified partial winning domain is not necessarily losing; it is outside the guarantee supplied by that result.

A missing controller entry must not be replaced silently by an arbitrary command. Any fallback policy must have its own declared behavior and guarantees.

For reachability and finite-task automaton objectives, completion ends the obligation to issue further commands under that objective. Continued operation requires a separately specified policy. Safety control, by contrast, remains active indefinitely while its guarantee is required.

The deployed controller must select commands from the synthesized policy without requiring new reachable-set computations or a new synthesis run. Evaluating a compressed or implicit policy is permitted, provided it preserves the certified command-selection semantics.

## 8. Optimizations and preservation of guarantees

### 8.1 General obligations

Optimization techniques may change computation order, storage representation, enclosure construction, or controller selection, provided the applicable mathematical contracts remain satisfied.

Every optimization must identify whether it:

- Preserves the existing symbolic transition relation exactly.
- Produces a different sound abstraction.
- Returns a certified subset of the maximal winning domain.
- Selects among commands already certified by synthesis.

These cases must not be conflated. Soundness alone does not establish equivalence, maximality, or cost optimality.

The prescribed state partition, physical input set, and specification semantics must remain unchanged. Internal subdivisions must satisfy [Section 4.4](#44-optional-enclosure-refinements) and must not introduce independently controlled symbolic states.

### 8.2 On-demand transition computation

Transitions may be computed only when required by synthesis, without constructing the complete transition relation in advance.

For a fixed model, enclosure procedure, and numerical configuration, an on-demand computation of $g(\xi,\sigma)$ must have the same mathematical meaning as its eager counterpart.

An uncomputed transition is unknown. It must not be interpreted as empty, safe, losing, or absent.

A predecessor decision may be established without enumerating every successor when an equivalent certified operation proves the required condition. In particular:

- A positive predecessor decision requires a command with nonempty successors entirely contained in the candidate set.
- A negative predecessor decision requires ruling out every command.
- An unresolved decision must remain distinguishable from either result.

A complete on-demand synthesis result must equal the winning domain obtained from the same fixed abstraction and objective by complete eager synthesis. The selected controller need not be identical if several valid commands exist.

It is not necessary to compute unused transitions when the claimed result can be established without them. Early termination must follow the partial-result contracts of Section 6.

Cached transitions may be reused only while all data and conventions affecting their meaning remain valid.

### 8.3 Compressed representations and reductions

Explicit, sparse, symbolic, factored, and other compressed representations must preserve the logical operations required by synthesis.

A representation advertised as exact must preserve the represented sets, transition relation, and predecessor decisions. Differences in physical storage must not change the mathematical result.

A reduction that groups states or solves smaller component problems must provide a correctness argument connecting its result to the original symbolic system. This argument must cover:

- Preservation of specification semantics.
- Sound treatment of every possible original successor.
- Recovery of a valid original command from each selected reduced command.
- Controller memory and initialization, where applicable.

If the reduction is claimed to preserve the maximal winning domain, it must establish completeness as well as soundness. Otherwise, its result must be identified as a certified subset and must not be presented as satisfying a maximality requirement.

Domain sizes and coverage percentages must refer to original symbolic states, accounting for the number of states represented by each compressed or reduced object.

### 8.4 Changes to the abstraction

Alternative enclosure methods may produce different certified sets $\mathbb{Y}_{\xi,\sigma}$ and therefore different sound transition relations.

Such changes must preserve the enclosure and transition contracts of Sections 4 and 5. They must be identified when comparing winning domains or benchmarking synthesis.

A claim of equivalence between eager and on-demand computation applies only when both use the same abstraction. It does not require different enclosure methods to produce identical results.

If refinement changes a transition relation during synthesis, previously established decisions must remain justified for the updated relation or be recomputed. The reported controller and winning-domain claims must refer to a clearly defined final abstraction.

### 8.5 Controller optimization under a cost

Cost optimization is optional and must preserve the specification guarantee.

For safety synthesis, an optimized controller must select commands from the admissible set $H(\xi)$ defined in [Section 6.2](#62-safety-controller-synthesis).

For reachability and automaton-based objectives, command selection must preserve the certified progress condition or provide an alternative proof of finite-time completion. Remaining inside the winning domain alone is insufficient.

Before making a cost-optimality claim, the optimization problem must specify:

- The stage cost and any terminal cost.
- The optimization horizon and discount factor, where applicable.
- The treatment of nondeterministic successors.
- The admissible controller class and initial states covered.
- Whether the result is exact, approximate, or heuristic.

When the objective uses worst-case successors, the optimization must account for every successor admitted by the selected abstraction.

Selecting a command with the lowest immediate cost does not establish optimality for an accumulated-cost objective. Likewise, solving a finite-horizon problem does not establish infinite-horizon optimality.

If optimization restricts the admissible commands or reduces the certified domain, those restrictions must be explicit. Any optimality claim is relative to the declared abstraction, objective, and controller class.

### 8.6 Certification of optimized results

An optimized implementation must provide sufficient evidence to establish the mathematical claims it reports.

Agreement on sampled trajectories or benchmark instances is useful for validation, but does not replace the required soundness or equivalence argument.

Backend acceleration and compiler optimizations remain subject to [Section 4.5](#45-numerical-soundness-and-failure-handling). When numerical differences produce different sound abstractions, the results must be assessed against their respective abstractions.

Incomplete, heuristic, and certified results must remain distinguishable. No performance improvement justifies silently weakening a declared guarantee.
