# The expression library

`sofa::simulation::expression` (module `Sofa.Simulation.Core`, header `<sofa/simulation/expression/Expressions.h>`)

The library lets a solver write the mathematics it needs (energies, gradients, operators, residuals, linear systems) as **lazy expressions over the mapping graph**. It derives the derivatives itself and evaluates everything on demand by calling the components of the scene. The solver never handles vector identifiers (`MultiVecId`), visitors, or the order in which mappings, force fields and masses must be called.

```cpp
namespace expr = sofa::simulation::expression;

expr::Context ctx(mappingGraph);
auto x = ctx.point();                  // the positions of the scene
auto E = ctx.potential(x);             // total energy: nothing is computed yet
auto g = expr::grad(E, x);             // its gradient (g = -forces)
auto H = expr::grad(g, x);             // its Hessian, as a lazy linear operator (H = -stiffness)

expr::Program program(ctx);
SReal energy = program.evaluate(E);    // now the components are called
```

---

## Contents

1. [Concepts: Context, Program, LinearSystem](#1-concepts-context-program-linearsystem)
2. [Usage guide](#2-usage-guide)
3. [Example: a Newton backward Euler scheme](#3-example-a-newton-backward-euler-scheme)
4. [Vocabulary and sign conventions](#4-vocabulary-and-sign-conventions)
5. [How it is implemented](#5-how-it-is-implemented)
6. [Limitations and roadmap](#6-limitations-and-roadmap)
7. [File map](#7-file-map)

---

## 1. Concepts: Context, Program, LinearSystem

The library separates **what** is computed from **where it is stored and when it is computed**:

| Object | Role | Analogy | Holds memory? | Calls components? |
|---|---|---|---|---|
| `Context` | Describes the scene as mathematics: variables, the potential, the metric, projections. Builds expressions. | the front end of a compiler, which produces the IR | no | no |
| `Scalar`, `Field`, `LinOp` | Handles to expressions (nodes of a DAG). | the IR | no | no |
| `grad`, `jvp`, `vjp`, `transpose`, `substitute` | Transform expressions into new expressions. | compiler passes | no | no |
| `Program` | Evaluates expressions: allocates vectors, calls the components in the right order, caches results, stores values into variables. | the runtime / interpreter | **yes** | **yes** |
| `LinearSystem` | Solves `A u = b` for an operator `A` with any SOFA `LinearSolver`. | a backend targeting the linear solvers | through the solver | yes |

**Context.** It is built from a `MappingGraph` and is purely symbolic. It knows the root states (the main mechanical states of the graph) and how to compose the components into the functions of the scene:

- `potential(x)` or `potential(x, r)`: the sum of all scalar functions (force fields), composed with the mappings;
- `metric(x)`: the sum of all metrics (masses), pulled back to the root states;
- `project(f)`: the projective constraints;
- variables: `point`, `tangent` and `cotangent` are bound to vectors of the scene; `newPoint` and `newTangent` are owned by the program.

Building expressions costs nothing at run time. It just creates nodes.

**Program.** It is created from a `Context` and is the only object that touches the scene. It knows where each variable is stored, which values are already computed, and what each component currently has cached internally. Its interface is small:

- `assign(variable, value)` writes a value into a variable;
- `evaluate(scalar)` and `squaredNorm(field)` read values;
- `apply(op, in, out)` applies an operator matrix-free, as a low-level escape hatch.

**LinearSystem.** It connects an operator to a SOFA linear solver. The caller doesn't know, and doesn't need to know, whether the solver assembles a matrix (e.g. `SparseLDLSolver`) or works matrix-free (e.g. `CGLinearSolver`).

### Lifetimes

- The `Context` must outlive the `Program` and the `LinearSystem` built from it, because they keep a reference to it.
- Expressions (`Field`, ...) keep their `Graph` alive through a `shared_ptr`.
- A `Program` frees the vectors it allocated when it is destroyed.
- When the mapping graph changes (in practice, every time step for an `ImplicitIntegrationScheme`), rebuild the `Context`, the expressions and the `Program`. This is cheap: the expressions are small, and nothing was evaluated yet.

---

## 2. Usage guide

### 2.1 Variables

```cpp
auto x  = ctx.point("x", xResult);   // bound to a vector of the scene (default: vec_id::position)
auto v  = ctx.tangent("v", vResult); // bound to a vector of the scene (default: vec_id::velocity)
auto f  = ctx.cotangent("f");        // bound to a vector of the scene (default: vec_id::force)
auto x0 = ctx.newPoint("x0");        // owned by the Program, zero until assigned
auto dv = ctx.newTangent("dv");      // owned by the Program, zero until assigned
```

Variables live on the **root states** of the mapping graph. Values on the mapped states are derived by the library through the mappings.

Variables are identified by their name within a `Context`: two calls with the same name return the same variable.

### 2.2 Building expressions

| Expression | Type | Meaning |
|---|---|---|
| `ctx.potential(x)`, `ctx.potential(x, r)` | `Scalar` | Ψ(x; r) = Σₖ ψₖ(φₖ(x); Jₖ(x) r) |
| `expr::grad(E, x)` | `Field` (cotangent) | generalized gradient g = ∂Ψ/∂x |
| `expr::grad(g, x)` | `LinOp` | Jacobian ∂g/∂x (Hessian, H) |
| `expr::grad(g, r)` | `LinOp` | ∂g/∂r (dissipation) |
| `ctx.metric(x)` | `LinOp` | metric M(x) = Σₖ Jₖᵀ Mₖ Jₖ (mass) |
| `op(t)` | `Field` | applies a lazy operator to a symbolic field |
| `a + b`, `a - b`, `-a`, `s * a` | same type | linear combinations of scalars, fields and operators |
| `expr::retract(x, t)` | `Field` (point) | x ⊕ t, a point moved along a tangent |
| `expr::substitute(e, var, value)` | same type | `e` with `var` replaced by `value` |
| `ctx.project(f)` | `Field` | projection onto the admissible directions (projective constraints) |
| `expr::jvp`, `expr::vjp`, `expr::transpose` | | forward and reverse products, adjoint |

`substitute` is how a solver expresses dependencies between variables. Write a residual with a point variable `x`, then make the point a function of the unknown:

```cpp
auto R  = M(v - v0) / h + g;                          // written in terms of x
auto Rv = expr::substitute(R, x, expr::retract(x0, h * v)); // now a function of v only
auto A  = expr::grad(Rv, v);                          // includes dx/dv = h through the retraction
```

### 2.3 Missing rules

Some derivatives are not provided by the components, such as third derivatives, ∂M/∂x, or the derivative of a mapped rate with respect to the point. By default, asking for one throws `MissingRuleError`. To accept the usual approximations of SOFA solvers explicitly, and get the list of what was dropped:

```cpp
sofa::type::vector<std::string> neglected;
auto H = expr::grad(g, x, { expr::MissingRulePolicy::Neglect, &neglected });
```

### 2.4 Evaluating

```cpp
expr::Program program(ctx);
program.mechanicalParams().setDt(dt);   // parameters forwarded to the components

SReal e   = program.evaluate(E);        // scalar
SReal res = program.squaredNorm(R);     // squared norm of a tangent or cotangent field
program.assign(f, -g);                  // writes the forces into vec_id::force
program.assign(x, expr::retract(x0, h * v));
```

`assign(variable, value)` is the only way to change the state of the computation. It does the following:

- it evaluates `value`, reusing everything already computed;
- it writes the result into the storage of `variable`;
- if the variable is bound to the scene, it **propagates the value to the mapped states** (pushforward), so that other components (collision, visual, assembly) see a consistent scene;
- it invalidates only the cached values that depend on the variable;
- if `value` is a computed expression, such as `x0 ⊕ h·v`, it records that `value` is now stored in `variable`, so later evaluations of `value` read the variable instead of recomputing it. This record is dropped when a variable that `value` depends on is assigned. If `value` is itself a variable (`assign(saved, x)`), nothing is recorded: it is a plain copy, and both variables keep their own storage.

### 2.5 Solving linear systems

```cpp
expr::LinearSystem system(program, A, l_linearSolver.get());
system.assemble();          // the solver builds its system (matrix or matrix-free)
system.solve(rhs, dv);      // dv <- A^-1 rhs ; dv must be a tangent variable
```

`A` must have the structure every SOFA linear solver understands: **A = m M + b B + k K**, with one factor per kind shared by all components. The library recognizes this structure in the expression of `A` and finds the factors. If `A` doesn't fit, the constructor throws and names the term that doesn't fit.

Two requirements:

- **Projection.** The projective constraints are applied by the linear system. An outer `project` in `A` is accepted, and `rhs` should be projected with `ctx.project`.
- **Linearization point in the scene.** The point (and rate) at which `A` is linearized must be stored in the scene, because components assemble at their current state. In practice, `assign` the point to a bound variable before `assemble()`. Otherwise `assemble()` throws.

### 2.6 Inspecting

```cpp
std::cout << g.toString();                         // the DAG, one SSA line per node
std::cout << expr::Program::describe(H);           // the task list, with the SOFA call of each task
std::cout << program.nbExecutedTasks();            // instrumentation (e.g. to check caching)
```

Example output of `describe(H)` for `X --SquareMapping--> Y`, with a force field on each state:

```
task %0 = Variable<x>()  ->  bound or owned vector
task %1 = Map[phi](%0)  ->  BaseMapping::apply
task %3 = Variable<dx#0>()  ->  bound or owned vector
task %4 = Pushforward[phi](%0, %3) after %1  ->  BaseMapping::applyJ
task %5 = Gradient[psi2](%1, %2)  ->  resetVec ; BaseForceField::addForce ; vOp(out = -out)
task %6 = GradientDerivative[psi2]<a=1,b=0>(%1, %2, %4) after %5  ->  resetVec ; BaseForceField::addDForce (kFactor=-a, bFactor=-b)
task %7 = Pullback[phi](%0, %6) after %1  ->  resetVec ; BaseMapping::applyJT
task %8 = PreparePullbackDerivative[phi](%0, %5) after %1  ->  BaseMapping::updateK
task %9 = PullbackDerivative[phi](%0, %5, %3) after %8  ->  resetVec ; BaseMapping::applyDJT (kFactor=1, dx=t, f=c)
...
```

---

## 3. Example: a Newton backward Euler scheme

`NewtonBackwardEulerIntegrationScheme` (`Sofa.Component.IntegrationScheme.Backward`) is written only with the library. The scheme states its residual:

- x(v) = x₀ ⊕ h v
- R(v) = M (v − v₀)/h + g(x(v), v) + r_M M v + r_K H v

Everything else is derived. The Newton operator is A = ∂R/∂v = (1/h + r_M) M + ∂g/∂v + (h + r_K) H, up to the neglected terms.

```cpp
// expressions, built once per time step
const auto g  = expr::grad(ctx.potential(x, v), x);
const auto M  = ctx.metric(x);
const auto R  = (1 / h) * M(v - v0) + g + rM * M(v) + rK * expr::grad(g, x, neglect)(v);
xOfV          = expr::retract(x0, h * v);
const auto Rv = expr::substitute(R, x, xOfV);
force  = -expr::substitute(g, x, xOfV);
rhs    = ctx.project(-Rv);
system = std::make_unique<expr::LinearSystem>(program, expr::grad(Rv, v, neglect), linearSolver);

// time step
program.assign(x0, ctx.point("position"));
program.assign(v0, ctx.tangent("velocity"));
program.assign(v, v0);
program.assign(x, xOfV);
for (each Newton iteration)
{
    program.assign(f, force);                 // forces exposed to the other components
    if (program.squaredNorm(rhs) <= threshold) break;
    system->assemble();
    system->solve(rhs, dv);
    program.assign(v, v + dv);
    program.assign(x, xOfV);
}
```

The same code works with `CGLinearSolver` (matrix-free) and `SparseLDLSolver` (assembled). See `examples/Component/IntegrationScheme/Backward/NewtonBackwardEulerIntegrationScheme.scn`. With one Newton iteration it matches the analytic linearly implicit Euler solution (`NewtonBackwardEulerIntegrationScheme_test`).

---

## 4. Vocabulary and sign conventions

The library uses the vocabulary of differential geometry, not of mechanics. SOFA names appear only in the lowering.

| Library | Meaning | SOFA component / method |
|---|---|---|
| state | holds a point, tangents and cotangents | `BaseMechanicalState` |
| point | primal coordinates | `VecCoord` (positions) |
| tangent | velocity-like vector | `VecDeriv` (velocities, dx) |
| cotangent | linear form on tangents | `VecDeriv` (forces) |
| mapping φ | differentiable map between spaces | `BaseMapping` |
| pushforward J t | Jacobian-vector product | `applyJ` |
| pullback Jᵀ c | vector-Jacobian product | `applyJT` |
| pullback derivative | d(Jᵀc)/dx · t | `updateK` + `applyDJT` (geometric stiffness) |
| scalar function ψ(y; r) | real function, its gradient may depend on a rate r | `BaseForceField` |
| gradient g | ∂ψ/∂y (generalized) | **−** `addForce` |
| gradient derivative | (a ∂g/∂y + b ∂g/∂r) t | **−** `addDForce` (kFactor, bFactor) |
| metric M | symmetric positive operator on tangents | `BaseMass::addMDx` |
| projection P | admissible directions | `BaseProjectiveConstraintSet::projectResponse` |

Signs: forces are f = −g, the stiffness is K = −H, the damping is B = −∂g/∂r. The lowering is the only place that knows it.

---

## 5. How it is implemented

### 5.1 The IR: a hash-consed DAG (`Expression.h`)

An expression is a DAG of immutable `Node`s, owned by a `Graph`. Each node has:

- an `Op`: leaves `Variable`, `Zero`, `Constant`; structural `Join`, `Sum`, `Scale`, `Retract`, `Project`; component calls `Map`, `Pushforward`, `Pullback`, `PreparePullbackDerivative`, `PullbackDerivative`, `Value`, `Gradient`, `GradientDerivative`, `MetricProduct`;
- a `Space` (`Scalar`, `Point`, `Tangent`, `Cotangent`, `None`);
- the states it lives on;
- the component it calls;
- its inputs.

Every primitive node is one call to a virtual method of a component.

**Hash-consing.** The graph keeps a table keyed by (op, space, component, inputs, states, factors, name). Building the same node twice returns the same object. This gives common-subexpression elimination for free. It is also how a derivative shares the evaluation of the function it derives: the `Gradient` node inside the Hessian is the same object as the one in `g`.

**Canonicalization.** The builders simplify as they build:

- `scale(1, n) = n`, `scale(a, scale(b, n)) = scale(ab, n)`, `scale(a, 0) = 0`;
- sums are flattened and drop zeros;
- linear ops pull scales out of their linear argument and return zero for a zero argument.

Differentiation therefore produces no trivially redundant terms.

**Hidden state as explicit edges.** Components cache data in their primal call and reuse it in their derivative calls: a nonlinear mapping computes J in `apply`, a force field caches per-element data in `addForce`. This hidden dependency becomes an explicit `linearization` edge:

- `Pushforward`, `Pullback` and `PreparePullbackDerivative` point to `Map(x)`;
- `PullbackDerivative` points to `PreparePullbackDerivative(x, c)`;
- `GradientDerivative` points to `Gradient(y, r)`.

A linearization edge is scheduled before the node but is never differentiated.

**Joins.** A field on several states is a `Join` of per-state pieces, e.g. root positions and mapped positions. A join aliases: it costs no copy.

### 5.2 Building the scene functions (`Context.cpp`)

`potential(x, r)` walks the mapping graph top-down:

- it builds `Map` and `Pushforward` nodes, giving the point and rate on every state;
- it adds one `Value` node per force field on the gathered inputs;
- it sums them.

`metric(x)` builds Σ Jᵀ M J through pushforwards, `MetricProduct` nodes and pullbacks. It returns a `LinOp` whose seed is a fresh variable.

### 5.3 Differentiation (`Rules.h`, `Differentiation.cpp`)

All calculus is in one rule table (`jvpRule`, `vjpRule`). Each op lists its forward rule (JVP) and its reverse rule (VJP) in terms of other ops of the IR:

| op | forward (JVP) | reverse (VJP) |
|---|---|---|
| `Retract(x, t)` | dx + dt | x ← ct, t ← ct |
| `Project(u)` | Project(du) | u ← Project(ct) |
| `Map(x)` | Pushforward(x, dx) | x ← Pullback(x, ct) |
| `Pushforward(x, t)` | Pushforward(x, dt); wrt x: none | t ← Pullback(x, ct) |
| `Pullback(x, c)` | Pullback(x, dc) + PullbackDerivative(x, c, dx) | c ← Pushforward(x, ct); x ← PullbackDerivative(x, c, ct) |
| `Value(y, r)` | none | y ← s · Gradient(y, r) |
| `Gradient(y, r)` | GD⟨1,0⟩(dy) + GD⟨0,1⟩(dr) | y ← GD⟨1,0⟩(ct), r ← GD⟨0,1⟩(ct) |
| `GradientDerivative⟨a,b⟩(t)` | GD⟨a,b⟩(dt); wrt y, r: none (third order) | t ← GD⟨a,b⟩(ct) |
| `MetricProduct(y, t)` | MP(y, dt); wrt y: none | t ← MP(y, ct) |

Some reverse rules use the symmetry of second derivatives.

The sweeps are generic:

- `grad(Scalar, x)` is a **reverse sweep** seeded with 1. It visits the DAG in reverse topological order and accumulates cotangents.
- `grad(Field, x)` is a **forward sweep** seeded with a fresh tangent variable `dx#k`. It returns a `LinOp`.

Sub-expressions that don't depend on the differentiation variable are not differentiated (pruning). This is why `grad(g, r)` only keeps rate-dependent terms.

The table is closed under what a gradient and a Hessian need. A third-order request finds no rule and throws, unless `MissingRulePolicy::Neglect` is used.

### 5.4 Linear operators

A `LinOp` is a pair (seed, output): `op(t) = output[seed := t]`. This is the "linearize" of JAX: the output captures the linearization point (points, intermediate cotangents) as non-seed inputs.

- **Applying** an operator to a symbolic field is a substitution.
- **Linear combinations** (`a*A + b*B`) first unify the seeds by substitution, then sum the outputs.
- **`transpose`** runs a reverse sweep on the output with respect to the seed.

### 5.5 Evaluation (`Program.cpp`)

**Slots.** Each node evaluated by the program has a slot. A slot holds the ids to read the value from, the writable ids, and flags:

- `bound`: the value is in a vector of the scene;
- `allocated`: the vector is owned by the program;
- `evaluated`: the value is up to date.

A variable bound to the scene uses the scene vector. Other nodes own a vector, allocated once with `VectorOperations::v_realloc` on all states, mapped ones included, and freed in the destructor.

**Scheduling.** `run(root)` walks the DAG in topological order, following inputs and linearization edges. It executes each node that is not evaluated yet. Executing a node means calling its lowering:

| op | lowering |
|---|---|
| `Map` | `BaseMapping::apply` |
| `Pushforward` | `BaseMapping::applyJ` |
| `Pullback` | `resetVec ; BaseMapping::applyJT` |
| `PreparePullbackDerivative` | `BaseMapping::updateK` |
| `PullbackDerivative` | `resetVec ; BaseMapping::applyDJT` (kFactor = 1, dx = t, f = c) |
| `Value` | `BaseForceField::getPotentialEnergy` |
| `Gradient` | `resetVec ; BaseForceField::addForce ; out = -out` |
| `GradientDerivative⟨a,b⟩` | `resetVec ; BaseForceField::addDForce` (kFactor = −a, bFactor = −b) |
| `MetricProduct` | `resetVec ; BaseMass::addMDx` (dx = t, factor = 1) |
| `Project` | `copy ; projectResponse` (through the mapping graph) |
| `Sum`, `Scale`, `Retract` | `vOp` |
| `Join` | aliasing of the per-state ids (no copy) |

**Component linearization tracking.** A component holds a single linearization in its internal cache. The program remembers, for each (component, kind of linearization), which node it currently holds. Before a derivative call, `ensureLinearized` re-executes the right linearization node if another one ran in between, e.g. a `Gradient` at another point.

**Caching and invalidation.** A node is evaluated at most once between changes:

- `assign(var, ...)` and `LinearSystem::solve` call `written(var)`, which invalidates only the nodes depending on `var`, through inputs, linearization edges and stored values;
- `apply(op, in, out)` re-evaluates only the nodes depending on the seed. The linearization (forces, maps, geometric stiffness) is reused across applications, which is what makes matrix-free iterations cheap.

**Stored values.** After `assign(x, xOfV)`, the program records that `xOfV` is stored in `x`, and the slot of `xOfV` reads the vector of `x`. Everything computed from `xOfV` then reads the scene: the components are linearized at the state the scene holds. The record is dropped when `x` or a dependency of `xOfV` is written; the node then computes into its own vector again. Variables are never recorded this way, since they already have storage: `assign(saved, x)` is a copy.

### 5.6 Lowering an operator to a linear solver (`LinearSystem.cpp`)

At construction, `LinearSystem` pattern-matches the expression of `A`:

- On the **output side**, it goes through `Sum`, `Join`, `Scale`, `Project` and `Pullback`. The linear system assembles through the mappings and applies the projection itself.
- It accepts three kinds of **leaves**:
  - `MetricProduct` contributes to **M**;
  - `GradientDerivative⟨a,b⟩` contributes −a to **K** and −b to **B**;
  - `PullbackDerivative` contributes to **K** (geometric stiffness).
- On the **input side**, it accepts `Scale`, `Pushforward`, `Project` and `Join` down to the seed. The product of the scales gives the coefficient.

Coefficients are accumulated per component and per kind. Each kind must have a single value across components; that value is the factor passed to the solver.

`assemble()` then does the following:

1. It evaluates every node of `A` that doesn't depend on the seed, i.e. the linearization.
2. It sets the mechanical parameters to the scene vectors holding the linearization point.
3. It writes the cotangents read by the geometric stiffness into the force vectors of the mapped states.
4. It calls `LinearSolver::getLinearSystem()->buildSystemMatrix(mparams)` with (m, b, k).

`solve(rhs, u)` then calls `setSystemSolution`, `setRHS`, `solveSystem` and `dispatchSystemSolution`. These are the same calls for every solver.

---

## 6. Limitations and roadmap

- **Assembly is delegated.** `LinearSystem` lowers to the M/B/K interface of the solvers, so an operator with per-component factors cannot be solved yet. The natural extension is an assembly backend: every op has a matrix counterpart (`getJs`, `buildStiffnessMatrix`, `buildDampingMatrix`, `buildMassMatrix`, `buildGeometricStiffnessMatrix`). It could reuse `MatrixLinearSystem` for patterns, mapped-matrix projection and parallel contributors.
- **Completeness is not checked.** A component of the graph missing from `A` is still assembled by the solver.
- **Cotangents on mapped states.** `assign` writes the cotangents on the root states only; the mapped states' force vectors are not updated, except for the geometric stiffness.
- **Neglected terms.** ∂M/∂x, the dependence of mapped rates on the point, and third derivatives have no rule. They throw by default and are listed with `Neglect`.
- **Retract** uses an identity differential, which is exact for vector spaces and first-order for rigid frames.
- **Parameters.** `grad(forces, parameters)` needs a parameter `Variable` kind, primitive ops for the derivatives with respect to parameters, and an extension of the force field API.
- **Performance.** The structure is in place but there are no optimizations yet:
  - no parallel execution of independent tasks (`TaskScheduler`);
  - no fusion: `Sum` terms written in place, the negation absorbed into `addForce`, one traversal for aM + bB + cK;
  - no reuse of dead vectors;
  - invalidation uses an O(n) dependency walk per assignment;
  - the expressions are rebuilt each time step.
- **Invalidation is explicit.** Changes made to the scene outside the program (by another component) are not detected. A future version could watch the Data counters of the bound vectors.

---

## 7. File map

| File | Contents |
|---|---|
| `Expressions.h` | umbrella header |
| `Expression.h/.cpp` | IR: `Space`, `Op`, `Node`, `Graph` (hash-consing, canonicalization, `substitute`), handles `Scalar` / `Field` / `LinOp`, arithmetic, `retract`, `substitute` |
| `Rules.h/.cpp` | the differentiation rule table, `DiffOptions`, `MissingRulePolicy` |
| `Differentiation.h/.cpp` | `grad`, `jvp`, `vjp`, `transpose`: forward and reverse sweeps |
| `Context.h/.cpp` | variables, `potential`, `metric`, `project`, built from a `MappingGraph` |
| `Program.h/.cpp` | evaluation: storage, scheduling, lowering to component calls, caching, `assign` |
| `LinearSystem.h/.cpp` | lowering of an operator to a SOFA `LinearSolver` |
| `../../../../test/ExpressionBasics_test.cpp` | small tests, one concept each, on a single state (good examples to start with) |
| `../../../../test/Expression_test.cpp` | unit tests on a mapped scene (`X --SquareMapping--> Y`) checked against analytic values |
