# The expression library

`sofa::simulation::expression`: module `Sofa.Simulation.Core`, header `<sofa/simulation/expression/Expressions.h>`.

This guide assumes no prior knowledge of the library, of automatic differentiation, or of the internals of SOFA solvers. Section 1 explains the problem and introduces every concept and word used afterwards. If you already know them, you can jump to [section 3](#3-the-four-objects-of-the-library).

---

## Contents

1. [Why this library?](#1-why-this-library)
2. [Background: the concepts and the vocabulary](#2-background-the-concepts-and-the-vocabulary)
3. [The four objects of the library](#3-the-four-objects-of-the-library)
4. [Tutorial: a first program, step by step](#4-tutorial-a-first-program-step-by-step)
5. [Usage guide](#5-usage-guide)
6. [Inspecting: four ways to print an expression](#6-inspecting-four-ways-to-print-an-expression)
7. [Complete example: a Newton backward Euler scheme](#7-complete-example-a-newton-backward-euler-scheme)
8. [How it is implemented](#8-how-it-is-implemented)
9. [Limitations and roadmap](#9-limitations-and-roadmap)
10. [File map](#10-file-map)
11. [Glossary](#11-glossary)

---

## 1. Why this library?

A SOFA simulation advances in time by **time steps**. At each step, a component called an **integration scheme** (also called an ODE solver, e.g. `EulerImplicitSolver`) computes the new positions and velocities of all objects. To do so, it needs mathematical quantities:

- the **forces** acting on the objects;
- often their **derivatives** (how forces change when positions change: the *stiffness*), to build and solve a **linear system** `A u = b`;
- the **mass**.

These quantities are not computed by the integration scheme itself. They are spread over many components of the scene: force fields, masses, mappings, constraints. Traditionally, an integration scheme gets them by:

1. manipulating **vector identifiers** (`MultiVecCoordId`, `MultiVecDerivId`) that name the vectors to read and write in every object;
2. launching **visitors** that walk the scene graph and call each component;
3. knowing the exact **order** of the calls (mappings first, forces after, then propagating back through the mappings...) and their **sign conventions**;
4. deriving by hand which derivative calls are needed (e.g. the stiffness, the "geometric stiffness" of mappings).

This is error-prone and hard to read: the mathematics of the scheme is buried under bookkeeping.

**The expression library** lets the integration scheme write only the mathematics:

```cpp
namespace expr = sofa::simulation::expression;

expr::Context ctx(mappingGraph);
auto x = ctx.point();                  // the positions of the scene
auto E = ctx.potential(x);             // the total energy: nothing is computed yet
auto g = expr::grad(E, x);             // its gradient (g = -forces)
auto H = expr::grad(g, x);             // its Hessian (H = -stiffness), computed by the library

expr::Program program(ctx);
SReal energy = program.evaluate(E);    // now the components are called
```

The library:

- **derives** the derivatives automatically (`grad`), so you never write a stiffness or a chain rule by hand;
- **evaluates** them on demand by calling the components in the right order, with the right signs;
- **stores** intermediate vectors and reuses what was already computed;
- **solves** linear systems with any SOFA linear solver.

The integration scheme never sees a vector identifier, a visitor, or a call order.

---

## 2. Background: the concepts and the vocabulary

This section introduces, in order: the SOFA scene, the mathematical objects that live on it, the idea of an expression, and automatic differentiation. Each new word is in **bold** when defined. All of them are also in the [glossary](#11-glossary).

### 2.1 The SOFA scene, seen by a solver

A SOFA scene is a tree of nodes holding components. For this library, the important components are:

| Component | What it is | Example |
|---|---|---|
| **mechanical state** (`MechanicalObject`) | stores the degrees of freedom (DOFs) of an object: positions, velocities, forces | the vertices of a mesh |
| **force field** (`ForceField`) | computes forces from the positions (and maybe velocities) of a state | a spring, an elastic material (FEM) |
| **mass** (`Mass`) | gives the inertia of a state | `UniformMass`, `MeshMatrixMass` |
| **mapping** (`Mapping`) | computes the positions of a state (the *child*) from the positions of another (the *parent*) | `BarycentricMapping` (a surface mesh following a volume mesh), `RigidMapping` |
| **projective constraint** | forbids motion in some directions | `FixedProjectiveConstraint` (fixed points) |
| **linear solver** | solves `A u = b` | `CGLinearSolver` (iterative, no matrix needed), `SparseLDLSolver` (direct, needs the matrix) |

States connected by mappings form the **mapping graph** (`MappingGraph`):

- a **root state** (also called *main* or *independent* state) is not computed from another one: its DOFs are the true unknowns of the simulation;
- a **mapped state** is computed by a mapping from its parent(s). Its DOFs are not unknowns: they are functions of the root DOFs.

Example used throughout this guide (and in the tests): a root state `X`, mapped to a state `Y` by a mapping `phi`. A force field `psi1` acts on `X`, and another one `psi2` acts on `Y`.

```
         X  (root state, position x)       <- force field psi1
         |
        phi  (mapping)
         v
         Y  (mapped state, position y = phi(x))   <- force field psi2
```

The force `psi2` computes on `Y` must be brought back to `X`, where the unknowns are. Doing this correctly is one of the main jobs of the library.

### 2.2 The mathematical objects: points, tangents, cotangents

The library uses the vocabulary of differential geometry. It is more general than the mechanical words, and it makes the rules of calculus clear. Here is the translation:

| Library word | Intuition | Mechanical example | SOFA type |
|---|---|---|---|
| **point** | a configuration; "where you are" | the positions `x` | `VecCoord` |
| **tangent** | a small motion, or a rate of change, from a point | velocities `v`, a displacement `dx` | `VecDeriv` |
| **cotangent** | something that measures tangents: it gives a number when combined with a tangent | forces `f` (force × velocity = power) | `VecDeriv` |
| **scalar** | a single number | an energy | `SReal` |

Why distinguish them, since tangents and cotangents have the same SOFA type?

- A **point** cannot always be added to another point. For a rigid body, a position contains a rotation (a quaternion): adding two of them makes no sense. You can only *move* a point along a tangent; this is called a **retraction** and is written `x ⊕ t` (`x (+) t` in ASCII). For plain positions, it is simply `x + t`.
- **Tangents** and **cotangents** both travel through mappings, but in **opposite directions** (next section). Keeping them apart avoids mistakes.

A **field** is a point, a tangent or a cotangent of the whole scene: it has one value on each state concerned. In the library, `Field` is the type of such an expression.

### 2.3 Mappings: pushforward and pullback

A mapping `phi` computes child positions from parent positions: `y = phi(x)`. Its **Jacobian** `J` is the matrix of its derivatives: it tells how `y` moves when `x` moves a little.

- A **pushforward** transports a tangent from the parent to the child: `dy = J dx`. Example: the velocities of a surface from the velocities of a volume. SOFA: `BaseMapping::applyJ`.
- A **pullback** transports a cotangent from the child to the parent: `f_x = Jᵀ f_y`. Example: a force on the surface becomes forces on the volume. SOFA: `BaseMapping::applyJT`.

Tangents go *down* the mapping graph (towards the mapped states), cotangents go *up* (towards the roots).

If the mapping is not linear, `J` itself depends on `x`. Then differentiating a pulled-back force gives an extra term, the derivative of `Jᵀ f` with respect to `x`. In mechanics, it is called the **geometric stiffness** of the mapping. SOFA: `BaseMapping::updateK` then `applyDJT`. The library adds it automatically when needed.

### 2.4 Energy, gradient, Hessian, metric, projection

- A force field is seen as a **scalar function** `psi`: a function giving a number (an energy) from the point of its state. Summed over all force fields, and composed with the mappings, this is the **potential** of the scene: `E(x) = psi1(x) + psi2(phi(x))`.
- Its **gradient** `g = ∂E/∂x` is a cotangent. For a conservative force, the force is minus the gradient: **f = −g**.
- The **Hessian** `H = ∂g/∂x` is the derivative of the gradient. It is a **linear operator** that maps a tangent to a cotangent: given a small displacement `dx`, `H dx` is the change of the gradient. In mechanics, `K = −H` is the **stiffness**.
- Some forces also depend on velocities (damping). The library writes a scalar function as `psi(y; r)`, where `r` is a **rate** (a tangent, usually the velocity). The gradient may then depend on `r`; its derivative with respect to `r` gives the **damping** matrix `B = −∂g/∂r`. Not every SOFA force derives from an energy; the library still calls `−force` a "gradient" (a **generalized gradient**).
- The **metric** `M` is a linear operator from tangents to cotangents that measures kinetic energy: in mechanics, it is the **mass** matrix. SOFA: `BaseMass::addMDx`.
- A **projection** `P` removes the directions forbidden by the projective constraints (e.g. it sets to zero the motion of fixed points). SOFA: `projectResponse`.

**Sign conventions.** SOFA components compute forces `f` and their derivatives `K = ∂f/∂x`, `B = ∂f/∂v`. The library computes gradients and their derivatives. The conversion is: **f = −g, K = −H, B = −∂g/∂r**. Only the lowest layer of the library (the *lowering*, section 8) knows about it; you always write gradients.

### 2.5 A linear operator, without a matrix

A **linear operator** `A` is anything that transforms a tangent `t` into `A t` linearly. It can be:

- **assembled**: stored as a sparse matrix, then multiplied;
- **matrix-free**: computed on demand by calling the components (e.g. `addDForce` computes `K dx` without building `K`).

Iterative solvers such as conjugate gradient (`CGLinearSolver`) only need products `A t`, so they can work matrix-free. Direct solvers (`SparseLDLSolver`) need the matrix. The library gives operators (`LinOp`) that work in both cases, and the user of the library doesn't need to know which one is used.

### 2.6 Expressions and lazy evaluation

An **expression** is a description of a computation, not its result. Writing

```cpp
auto g = expr::grad(E, x);
```

computes nothing: it builds a small graph saying "g is the gradient of E with respect to x". The actual computation happens later, when a value is requested (`program.evaluate`, `program.assign`, ...). This is **lazy evaluation**.

The graph of an expression is a **DAG** (directed acyclic graph): each **node** is an operation (call a mapping, add two vectors, ...), and its edges point to its **inputs**. The same sub-expression appears only once and is computed only once, even if it is used several times.

Benefits:

- the library sees the whole computation before running it, so it can order the calls, reuse values, and differentiate;
- building expressions is cheap: it only creates nodes.

### 2.7 Automatic differentiation

**Automatic differentiation** (autodiff) computes derivatives of an expression exactly, by applying the chain rule to each operation, without finite differences and without writing derivatives by hand. Each operation of the library has a known derivative (a **rule**), expressed with other operations of the library. For example:

- the derivative of `phi(x)` is the pushforward `J_phi(x) dx`;
- the derivative of `grad psi(y)` is the Hessian of `psi` applied to `dy`.

There are two ways to apply the chain rule:

- **forward mode** pushes a small change of the input (a tangent) through the operations, towards the output. It gives a *Jacobian-vector product* (**JVP**): `J t`. The library uses it to build operators such as the Hessian.
- **reverse mode** pulls a sensitivity of the output (a cotangent) back through the operations, towards the input. It gives a *vector-Jacobian product* (**VJP**): `Jᵀ c`. The library uses it to compute the gradient of a scalar.

A derivative is itself an expression, so it is also lazy, and it can be differentiated again (gradient → Hessian).

Some derivatives are not available from SOFA components, for instance third derivatives or the derivative of a mass with respect to positions. They are **missing rules**: asking for them throws an error, unless you explicitly accept to neglect them (section 5.3).

---

## 3. The four objects of the library

The library separates **what** is computed (the expressions) from **where it is stored and when it is computed** (the program). An analogy: the `Context` writes a recipe; the `Program` cooks it.

| Object | Role | Holds memory? | Calls components? |
|---|---|---|---|
| `Context` | Describes the scene as mathematics: variables, potential, metric, projection. Creates expressions. | no | no |
| `Scalar`, `Field`, `LinOp` | Expressions: a number, a field (point, tangent or cotangent), a linear operator. | no | no |
| `Program` | Evaluates expressions: allocates vectors, calls the components in the right order, reuses results, writes values into variables. | **yes** | **yes** |
| `LinearSystem` | Solves `A u = b` for an operator `A` with any SOFA linear solver. | through the solver | yes |

The functions `grad`, `jvp`, `vjp`, `transpose` and `substitute` transform expressions into new expressions; they never compute values.

### 3.1 Context: the symbolic side

A `Context` is built from a `MappingGraph`. It is purely symbolic: it never calls a component. It provides:

- **variables**, the named inputs of expressions (section 5.1);
- `potential(x)` or `potential(x, r)`: the sum of all force fields, composed with the mappings;
- `metric(x)`: the sum of all masses, brought back to the root states;
- `project(f)`: the projective constraints.

### 3.2 Program: the runtime side

A `Program` is created from a `Context`. It is the only object that touches the scene. It knows where each variable is stored, which values are already computed, and what each component has currently cached. Its interface is small:

- `assign(variable, value)` writes the value of an expression into a variable;
- `evaluate(scalar)` and `squaredNorm(field)` return numbers;
- `apply(op, in, out)` applies an operator to a vector, as a low-level escape hatch.

### 3.3 LinearSystem: solving

A `LinearSystem` connects an operator to a SOFA linear solver. The code is the same whether the solver assembles a matrix (`SparseLDLSolver`) or works matrix-free (`CGLinearSolver`).

### 3.4 Lifetimes

- The `Context` must outlive the `Program` and the `LinearSystem` built from it.
- Expressions keep their graph of nodes alive (through a `shared_ptr`).
- A `Program` frees the vectors it allocated when it is destroyed.
- When the mapping graph changes (in practice, at each time step for an implicit integration scheme), rebuild the `Context`, the expressions and the `Program`. This is cheap: expressions are small, and nothing was evaluated yet.

---

## 4. Tutorial: a first program, step by step

This tutorial follows the tests of `test/ExpressionBasics_test.cpp`, which use one state with two DOFs, a force field and a mass. Each test there shows one concept; reading them is a good way to learn.

**Step 1: create a context and a variable.**

```cpp
namespace expr = sofa::simulation::expression;

expr::Context ctx(mappingGraph);
const auto x = ctx.point();          // the positions of the scene (vec_id::position)
```

`x` is a variable: a named input, bound here to the position vectors of the scene.

**Step 2: build expressions.**

```cpp
const auto E = ctx.potential(x);     // Scalar: total energy
const auto g = expr::grad(E, x);     // Field (cotangent): gradient = -forces
const auto H = expr::grad(g, x);     // LinOp: Hessian = -stiffness
```

Nothing was computed. You can print the expressions to see what they mean (section 6):

```cpp
std::cout << expr::formula(g, "g");   // g = grad mass(x) + grad psi(x)
```

**Step 3: evaluate.**

```cpp
expr::Program program(ctx);
const SReal energy = program.evaluate(E);    // calls getPotentialEnergy on each force field
program.assign(ctx.cotangent("f"), -g);      // computes the forces, writes them into vec_id::force
```

After `assign`, the force vectors of the scene contain `-g`, exactly as if `computeForce` had been called.

**Step 4: apply an operator.**

```cpp
const auto Hv = H(ctx.tangent("v"));         // the Hessian applied to the velocities: a Field
const SReal n2 = program.squaredNorm(Hv);    // calls addDForce, reusing the addForce of step 3
```

Applying an operator to a field gives a field. The second evaluation reuses what was computed: the program knows that `g` is up to date, so `addForce` is not called again.

**Step 5: solve a linear system.**

```cpp
const auto dv = ctx.newTangent("dv");                          // a vector owned by the program
const auto A  = ctx.metric(x) + h * h * H;                     // A = M + h² H
expr::LinearSystem system(program, A, linearSolver);
system.assemble();
system.solve(ctx.project(-g), dv);                             // dv = A⁻¹ P(-g)
```

---

## 5. Usage guide

### 5.1 Variables

A **variable** is a named input of expressions. It is either **bound** to vectors of the scene, or **owned** by the program:

```cpp
auto x  = ctx.point("x", xResult);   // bound to a vector of the scene (default: vec_id::position)
auto v  = ctx.tangent("v", vResult); // bound to a vector of the scene (default: vec_id::velocity)
auto f  = ctx.cotangent("f");        // bound to a vector of the scene (default: vec_id::force)
auto x0 = ctx.newPoint("x0");        // owned by the Program, zero until assigned
auto dv = ctx.newTangent("dv");      // owned by the Program, zero until assigned
```

- Bound variables are how the solver reads and writes the scene: other components (collision, rendering) see these vectors.
- Owned variables are temporary storage of the solver (the state at the beginning of the step, a correction, ...).

Variables live on the **root states**. Values on the mapped states are derived by the library through the mappings.

Variables are identified by their name within a `Context`: two calls with the same name return the same variable.

### 5.2 Building expressions

| Expression | Type | Meaning |
|---|---|---|
| `ctx.potential(x)`, `ctx.potential(x, r)` | `Scalar` | E(x; r) = Σₖ ψₖ(φₖ(x); Jₖ(x) r): sum of the force fields, through the mappings |
| `expr::grad(E, x)` | `Field` (cotangent) | gradient g = ∂E/∂x (= −forces) |
| `expr::grad(g, x)` | `LinOp` | Hessian H = ∂g/∂x (= −stiffness) |
| `expr::grad(g, r)` | `LinOp` | ∂g/∂r (= −damping) |
| `ctx.metric(x)` | `LinOp` | metric M(x) = Σₖ Jₖᵀ Mₖ Jₖ (mass) |
| `op(t)` | `Field` | applies an operator to a field |
| `a + b`, `a - b`, `-a`, `s * a` | same type | linear combinations of scalars, fields and operators |
| `expr::retract(x, t)` | `Field` (point) | x ⊕ t: a point moved along a tangent |
| `expr::substitute(e, var, value)` | same type | `e` where `var` is replaced by `value` |
| `ctx.project(f)` | `Field` | projection onto the admissible directions (projective constraints) |
| `expr::jvp`, `expr::vjp`, `expr::transpose` | | forward product, reverse product, transposed operator |

`substitute` is how a solver expresses that a variable depends on another. Write a residual with a point variable `x`, then make the point a function of the unknown `v`:

```cpp
auto R  = M(v - v0) / h + g;                                // written in terms of x
auto Rv = expr::substitute(R, x, expr::retract(x0, h * v)); // now a function of v only
auto A  = expr::grad(Rv, v);                                // includes dx/dv = h through the retraction
```

### 5.3 Missing rules

Some derivatives are not provided by the components: third derivatives, ∂M/∂x (the derivative of the mass with respect to positions), or the derivative of a mapped rate with respect to the point. By default, asking for one throws `MissingRuleError`, so that no approximation is ever made silently. SOFA solvers usually neglect these terms. To accept this explicitly, and get the list of what was dropped:

```cpp
sofa::type::vector<std::string> neglected;
auto H = expr::grad(g, x, { expr::MissingRulePolicy::Neglect, &neglected });
```

### 5.4 Evaluating

```cpp
expr::Program program(ctx);
program.mechanicalParams().setDt(dt);   // parameters forwarded to the components

SReal e   = program.evaluate(E);        // scalar
SReal res = program.squaredNorm(R);     // squared norm of a tangent or cotangent field
program.assign(f, -g);                  // writes the forces into vec_id::force
program.assign(x, expr::retract(x0, h * v));
```

`assign(variable, value)` is the only way to change the state of the computation. It:

1. evaluates `value`, reusing everything already computed;
2. writes the result into the storage of `variable`;
3. if the variable is bound to the scene, **propagates the value to the mapped states** (pushforward), so that the other components see a consistent scene;
4. invalidates only the cached values that depend on the variable (they will be recomputed when needed);
5. if `value` is a computed expression, such as `x0 ⊕ h·v`, remembers that `value` is now stored in `variable`. Later evaluations of `value` read the variable instead of recomputing it. This is forgotten when a variable that `value` depends on is assigned. If `value` is itself a variable (`assign(saved, x)`), nothing is remembered: it is a plain copy, and both variables keep their own storage.

### 5.5 Solving linear systems

```cpp
expr::LinearSystem system(program, A, l_linearSolver.get());
system.assemble();          // the solver builds its system (matrix or matrix-free)
system.solve(rhs, dv);      // dv <- A^-1 rhs ; dv must be a tangent variable
```

SOFA linear solvers understand operators of the form **A = m M + b B + k K**: a combination of mass, damping and stiffness, with one factor per kind shared by all components. The library recognizes this structure in the expression of `A` and finds the factors m, b and k. If `A` doesn't fit, the constructor throws and names the term that doesn't fit.

Two requirements:

- **Projection.** The projective constraints are applied by the linear system. An outer `project` in `A` is accepted, and `rhs` should be projected with `ctx.project`.
- **Linearization point in the scene.** The **linearization point** is the point (and rate) at which the derivatives in `A` are taken. Components assemble their matrices at their current state, so this point must be stored in the scene: `assign` it to a bound variable before `assemble()`. Otherwise `assemble()` throws.

---

## 6. Inspecting: four ways to print an expression

There are four views of the same expression, for different readers and questions:

| Call | Shows | For |
|---|---|---|
| `expr::formula(e, "name")` | **what** is computed, in mathematical notation | anyone reading or checking the math |
| `expr::Program::executionPlan(e, "name")` | **how** it is computed: the steps in order, each with its atomic operations (component calls, vector operations) | anyone wanting to know which SOFA methods are called, in which order, with which factors |
| `e.toString()` | **what** is computed, node by node (the internal representation) | debugging the library |
| `expr::Program::describe(e)` | **how** it is computed, one compact line per task | debugging the library |

`program.nbExecutedTasks()` counts the tasks executed so far: use it, for example, to check that a value is reused and not recomputed.

All outputs are ASCII, so they can go in any log. `NewtonBackwardEulerIntegrationScheme` prints the formulas of its residual and its Newton operator when `printLog` is on.

The examples below use the scene of section 2.1 (`X --phi--> Y`, force fields `psi1` on X and `psi2` on Y) and the Hessian `H = grad(grad(potential(x), x), x)`.

### 6.1 `formula`: the mathematics

```
H(dx) = J_phi(x)^T hess psi2(y) dx_y + dJ_phi(x)^T[grad psi2(y)] dx + hess psi1(x) dx
  where
    y    = phi(x)
    dx_y = J_phi(x) dx
```

Read it as: "the Hessian applied to a displacement `dx` is the sum of three terms: the Hessian of `psi2` applied to the displacement seen on Y, brought back to X; the geometric stiffness of `phi`; and the Hessian of `psi1`". This is the chain rule for `E(x) = psi1(x) + psi2(phi(x))`, derived by the library.

Notation:

| Printed | Meaning |
|---|---|
| `phi(x)` | the mapping `phi` applied to x |
| `J_phi(x) t` | its Jacobian applied to the tangent t (pushforward) |
| `J_phi(x)^T c` | the transposed Jacobian applied to the cotangent c (pullback) |
| `dJ_phi(x)^T[c] t` | derivative of Jᵀ c with respect to x, applied to t (geometric stiffness) |
| `psi(y)`, `psi(y; r)` | the scalar function (force field) `psi`; a zero rate is not printed |
| `grad psi(y; r)` | its gradient |
| `hess psi(y; r) t` | derivative of the gradient with respect to y, applied to t |
| `d_r grad psi(y; r) t` | derivative of the gradient with respect to the rate r, applied to t |
| `M_mu(y) t` | the metric (mass) `mu` applied to t |
| `x (+) t` | x moved along t (retraction) |
| `P u` | projection (projective constraints) |
| `join(a, b)` | a field made of pieces on different states |

Names of the components are their SOFA names (or their class names if they have none). Sub-expressions are named in the `where` clause:

- the point of a mapped state takes the name of the state (`y = phi(x)`);
- a tangent pushed to a mapped state is named after the tangent and the state (`dx_y`);
- any other sub-expression used more than once gets a name: `g_psi2` for the gradient of `psi2`, otherwise `p1`, `t1`, `c1` or `s1` for a point, a tangent, a cotangent or a scalar.

### 6.2 `executionPlan`: the atomic operations

```
Execution plan of H(dx)
  inputs: x (point), dx (tangent, operator input)
    1. y = phi(x)
         phi.apply(out: y, in: x)
    2. zero_y = 0
         resetVec(zero_y)
 *  3. dx_y = J_phi(x) dx   (uses the linearization of step 1)
         phi.applyJ(out: dx_y, in: dx)
    4. g_psi2 = grad psi2(y)
         resetVec(g_psi2)
         psi2.addForce(f: g_psi2, x: y, v: zero_y)   adds the force, i.e. -gradient
         vOp(g_psi2 = -g_psi2)
 *  5. c1 = hess psi2(y) dx_y   (uses the linearization of step 4)
         resetVec(c1)
         psi2.addDForce(df: c1, dx: dx_y, x: y, v: zero_y)   with kFactor = -1, bFactor = 0
 *  6. c2 = J_phi(x)^T c1   (uses the linearization of step 1)
         resetVec(c2)
         phi.applyJT(out: c2, in: c1)
    7. prepare dJ_phi(x)^T[g_psi2]   (uses the linearization of step 1)
         phi.updateK(childForce: g_psi2)
 *  8. c3 = dJ_phi(x)^T[g_psi2] dx   (uses the linearization of step 7)
         resetVec(c3)
         phi.applyDJT(out: c3, childForce: g_psi2)   with dx = dx, f = g_psi2, kFactor = 1
    9. zero_x = 0
         resetVec(zero_x)
   10. g_psi1 = grad psi1(x)
         resetVec(g_psi1)
         psi1.addForce(f: g_psi1, x: x, v: zero_x)   adds the force, i.e. -gradient
         vOp(g_psi1 = -g_psi1)
 * 11. c4 = hess psi1(x) dx   (uses the linearization of step 10)
         resetVec(c4)
         psi1.addDForce(df: c4, dx: dx, x: x, v: zero_x)   with kFactor = -1, bFactor = 0
 * 12. H(dx) = c2 + c3 + c4
         resetVec(H(dx))
         vOp(H(dx) += c2)
         vOp(H(dx) += c3)
         vOp(H(dx) += c4)
  12 steps, 9 component calls ; '*': re-executed at each application of the operator
```

How to read it:

- Each **step** computes one vector, named as in `formula`, and shows its formula. The indented lines below are its **atomic operations**: calls of component methods (`apply`, `addForce`, `addDForce`, `applyJT`, ...) with their arguments and factors, and vector operations (`resetVec` sets a vector to zero, `vOp` combines vectors).
- **"uses the linearization of step n"**: components keep data computed in one call for a later call. For instance, `addDForce` reuses what `addForce` computed at the same point (step 4 before step 5), and `applyJ` uses the Jacobian computed by `apply` (step 1 before step 3). The plan always orders these calls correctly.
- **`*`**: the step depends on the operator input `dx`. When the operator is applied to another vector (e.g. at each iteration of a conjugate gradient), only these steps run again; the other ones (forces, mappings) are reused. Here 6 of the 12 steps.
- The signs show the conventions of section 2.4: `addForce` adds −gradient, so its result is negated; `addDForce` with `kFactor = -1` gives `+H dx`.

This is the plan of a first evaluation from scratch. In a program, steps already up to date are skipped.

### 6.3 `toString` and `describe`: for library developers

`toString()` prints the internal representation (section 8.1), one node per line, with its operation, its inputs (`%n`), its space and its states:

```
%1 = Map[phi](%0) : point on {y}
%4 = Pushforward[phi](%0, %3) : tangent on {y}  after %1
%5 = Gradient[psi2](%1, %2) : cotangent on {y}
%6 = GradientDerivative[psi2]<a=1,b=0>(%1, %2, %4) : cotangent on {y}  after %5
```

`describe()` prints the same nodes as tasks, with a summary of their lowering:

```
task %1 = Map[phi](%0)  ->  BaseMapping::apply
task %4 = Pushforward[phi](%0, %3) after %1  ->  BaseMapping::applyJ
task %5 = Gradient[psi2](%1, %2)  ->  resetVec ; BaseForceField::addForce ; vOp(out = -out)
task %6 = GradientDerivative[psi2]<a=1,b=0>(%1, %2, %4) after %5  ->  resetVec ; BaseForceField::addDForce (kFactor=-a, bFactor=-b)
```

---

## 7. Complete example: a Newton backward Euler scheme

`NewtonBackwardEulerIntegrationScheme` (module `Sofa.Component.IntegrationScheme.Backward`) is an integration scheme written only with the library.

**The mathematics.** Backward (implicit) Euler finds the velocity `v` at the end of a time step of length `h`, starting from the position `x₀` and velocity `v₀`:

- the new position is x(v) = x₀ ⊕ h v;
- Newton's second law, M (v − v₀)/h = forces at the new position, gives the **residual** to cancel: R(v) = M (v − v₀)/h + g(x(v), v), plus Rayleigh damping terms r_M M v + r_K H v.

`R(v) = 0` is nonlinear in `v`. **Newton's method** solves it iteratively: at each iteration, solve the linear system `A dv = −R(v)` with `A = ∂R/∂v`, then update `v ← v + dv`. The library derives `A` itself: A = (1/h + r_M) M + ∂g/∂v + (h + r_K) H, up to the neglected terms.

**The code.** Only the residual is written; everything else is derived:

```cpp
// expressions, built once per time step
const auto g  = expr::grad(ctx.potential(x, v), x);
const auto M  = ctx.metric(x);
const auto R  = (1 / h) * M(v - v0) + g + rM * M(v) + rK * expr::grad(g, x, neglect)(v);
xOfV          = expr::retract(x0, h * v);
const auto Rv = expr::substitute(R, x, xOfV);       // the residual as a function of v only
force  = -expr::substitute(g, x, xOfV);
rhs    = ctx.project(-Rv);
system = std::make_unique<expr::LinearSystem>(program, expr::grad(Rv, v, neglect), linearSolver);

// time step
program.assign(x0, ctx.point("position"));
program.assign(v0, ctx.tangent("velocity"));
program.assign(v, v0);                       // initial guess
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

With `printLog`, the component prints:

```
R = grad mass(p1; v) + grad psi(p1; v) + 100*M_mass(p1) (v - v0)
  where
    p1 = x0 (+) 0.01*v
A(dv) = 0.01*hess mass(p1; v) dv + d_r grad mass(p1; v) dv + 0.01*hess psi(p1; v) dv + d_r grad psi(p1; v) dv + 100*M_mass(p1) dv
  where
    p1 = x0 (+) 0.01*v
```

(for one force field `psi`, a mass `mass`, h = 0.01 and no Rayleigh damping; the mass also appears as a scalar function because it contributes gravity.)

The same code works with `CGLinearSolver` (matrix-free) and `SparseLDLSolver` (assembled). See `examples/Component/IntegrationScheme/Backward/NewtonBackwardEulerIntegrationScheme.scn`. With one Newton iteration, it matches the analytic linearly implicit Euler solution (`NewtonBackwardEulerIntegrationScheme_test`).

---

## 8. How it is implemented

This section is for those who want to modify the library. It uses some compiler vocabulary: an **IR** (intermediate representation) is the internal data structure describing a computation; a **lowering** translates an operation of the IR into concrete calls.

### 8.1 The IR: a hash-consed DAG (`Expression.h`)

An expression is a DAG of immutable `Node`s, owned by a `Graph`. Each node has:

- an `Op` (operation):
  - leaves: `Variable`, `Zero`, `Constant`;
  - structural: `Join`, `Sum`, `Scale`, `Retract`, `Project`;
  - component calls: `Map`, `Pushforward`, `Pullback`, `PreparePullbackDerivative`, `PullbackDerivative`, `Value`, `Gradient`, `GradientDerivative`, `MetricProduct`;
- a `Space`: `Scalar`, `Point`, `Tangent`, `Cotangent`, or `None` for nodes without value;
- the states it lives on;
- the component it calls;
- its inputs.

Every component-call node is one call to a virtual method of a component.

**Hash-consing.** The graph keeps a table of its nodes, keyed by (op, space, component, inputs, states, factors, name). Building a node identical to an existing one returns the existing one. Identical sub-expressions are therefore shared automatically (*common-subexpression elimination*). This is also how a derivative shares the computation of the function it derives: the `Gradient` node inside the Hessian is the same object as the one in `g`.

**Canonicalization.** The builders simplify as they build:

- `scale(1, n) = n`, `scale(a, scale(b, n)) = scale(ab, n)`, `scale(a, 0) = 0`;
- nested sums are flattened, and zeros are dropped;
- linear operations pull scales out of their linear argument, and return zero for a zero argument.

Differentiation therefore produces no trivially redundant terms.

**Hidden state as explicit edges.** Components cache data in one call and reuse it in their derivative calls: a nonlinear mapping computes J in `apply`; a force field caches per-element data in `addForce`. This hidden dependency becomes an explicit **linearization edge**:

- `Pushforward`, `Pullback` and `PreparePullbackDerivative` point to `Map(x)`;
- `PullbackDerivative` points to `PreparePullbackDerivative(x, c)`;
- `GradientDerivative` points to `Gradient(y, r)`.

A linearization edge is scheduled before the node, but is never differentiated.

**Joins.** A field on several states is a `Join` of per-state pieces, e.g. the root positions and the mapped positions. A join costs no copy: it refers to the vectors of its pieces.

### 8.2 Building the scene functions (`Context.cpp`)

`potential(x, r)` walks the mapping graph from the roots down:

- it builds `Map` and `Pushforward` nodes, giving the point and the rate on every state;
- it adds one `Value` node per force field, on the inputs of its state;
- it sums them.

`metric(x)` builds Σ Jᵀ M J through pushforwards, `MetricProduct` nodes and pullbacks. It returns a `LinOp` whose input is a fresh variable.

### 8.3 Differentiation (`Rules.h`, `Differentiation.cpp`)

All the calculus is in one rule table (`jvpRule`, `vjpRule`). Each operation lists its forward rule (JVP) and its reverse rule (VJP), in terms of other operations of the IR. Notation: `dx` is the change of input x in forward mode; `ct` is the cotangent coming from the output in reverse mode; `GD⟨a,b⟩` is `GradientDerivative` with factor a on `hess` and b on `d_r grad`.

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

"none" is a missing rule. Some reverse rules use the symmetry of second derivatives.

The sweeps are generic:

- `grad(Scalar, x)` is a **reverse sweep** started with 1. It visits the DAG from the output to the inputs and accumulates cotangents.
- `grad(Field, x)` is a **forward sweep** started with a fresh tangent variable `dx#k` (the *seed*). It returns a `LinOp`.

Sub-expressions that don't depend on the differentiation variable are not differentiated (*pruning*). This is why `grad(g, r)` only keeps the rate-dependent terms.

The table contains everything a gradient and a Hessian need. A third-order request finds no rule and throws, unless `MissingRulePolicy::Neglect` is used.

### 8.4 Linear operators

A `LinOp` is a pair (seed, output): `op(t) = output with seed replaced by t`. The output keeps everything the operator depends on (the linearization point, intermediate cotangents) as other inputs. JAX users will recognize `linearize`.

- **Applying** an operator to a field is a substitution.
- **Linear combinations** (`a*A + b*B`) first give both operators the same seed by substitution, then sum the outputs.
- **`transpose`** runs a reverse sweep on the output with respect to the seed.

### 8.5 Evaluation (`Program.cpp`)

**Slots.** Each node evaluated by the program has a slot: the vector identifiers to read the value from, the writable identifiers, and flags:

- `bound`: the value is in a vector of the scene;
- `allocated`: the vector is owned by the program;
- `evaluated`: the value is up to date.

A variable bound to the scene uses the scene vector. Other nodes own a vector, allocated once with `VectorOperations::v_realloc` on all states, mapped ones included, and freed in the destructor.

**Scheduling.** `run(root)` walks the DAG in topological order (inputs before the nodes using them), following inputs and linearization edges. It executes each node that is not up to date. Executing a node means calling its **lowering**:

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
| `Join` | refers to the vectors of the pieces (no copy) |

`executionPlan` prints these operations with their actual arguments; it must be kept in sync with `Program::execute`.

**Component linearization tracking.** A component keeps a single linearization in its internal cache. The program remembers, for each (component, kind of linearization), which node it currently holds. Before a derivative call, `ensureLinearized` re-executes the right linearization node if another one ran in between, e.g. a `Gradient` at another point.

**Caching and invalidation.** A node is evaluated at most once between changes:

- `assign(var, ...)` and `LinearSystem::solve` call `written(var)`, which invalidates only the nodes depending on `var`, through inputs, linearization edges and stored values;
- `apply(op, in, out)` re-evaluates only the nodes depending on the seed. The linearization (forces, maps, geometric stiffness) is reused across applications, which makes matrix-free iterations cheap.

**Stored values.** After `assign(x, xOfV)`, the program records that `xOfV` is stored in `x`, and the slot of `xOfV` reads the vector of `x`. Everything computed from `xOfV` then reads the scene, so the components are linearized at the state the scene holds. The record is dropped when `x` or a dependency of `xOfV` is written; the node then computes into its own vector again. Variables are never recorded this way, since they already have storage: `assign(saved, x)` is a copy.

### 8.6 Lowering an operator to a linear solver (`LinearSystem.cpp`)

At construction, `LinearSystem` recognizes the structure of `A` by walking its expression:

- On the **output side**, it goes through `Sum`, `Join`, `Scale`, `Project` and `Pullback`. The linear system assembles through the mappings and applies the projection itself.
- It accepts three kinds of **leaves**:
  - `MetricProduct` contributes to **M**;
  - `GradientDerivative⟨a,b⟩` contributes −a to **K** and −b to **B**;
  - `PullbackDerivative` contributes to **K** (geometric stiffness).
- On the **input side**, it accepts `Scale`, `Pushforward`, `Project` and `Join` down to the seed. The product of the scales gives the coefficient.

Coefficients are accumulated per component and per kind. Each kind must have a single value across components; that value is the factor passed to the solver.

`assemble()` then:

1. evaluates every node of `A` that doesn't depend on the seed, i.e. the linearization;
2. sets the mechanical parameters to the scene vectors holding the linearization point;
3. writes the cotangents read by the geometric stiffness into the force vectors of the mapped states;
4. calls `LinearSolver::getLinearSystem()->buildSystemMatrix(mparams)` with (m, b, k).

`solve(rhs, u)` calls `setSystemSolution`, `setRHS`, `solveSystem` and `dispatchSystemSolution`: the same calls for every solver.

---

## 9. Limitations and roadmap

- **Assembly is delegated.** `LinearSystem` lowers to the M/B/K interface of the solvers, so an operator with per-component factors cannot be solved yet. The natural extension is an assembly backend: every operation has a matrix counterpart (`getJs`, `buildStiffnessMatrix`, `buildDampingMatrix`, `buildMassMatrix`, `buildGeometricStiffnessMatrix`). It could reuse `MatrixLinearSystem` for patterns, mapped-matrix projection and parallel contributors.
- **Completeness is not checked.** A component of the graph missing from `A` is still assembled by the solver.
- **Cotangents on mapped states.** `assign` writes the cotangents on the root states only; the mapped states' force vectors are not updated, except for the geometric stiffness.
- **Neglected terms.** ∂M/∂x, the dependence of mapped rates on the point, and third derivatives have no rule. They throw by default and are listed with `Neglect`.
- **Retract** uses an identity differential, which is exact for vector spaces and first-order for rigid frames.
- **Parameters.** `grad(forces, parameters)` needs a parameter `Variable` kind, operations for the derivatives with respect to parameters, and an extension of the force field API.
- **Performance.** The structure is in place but there are no optimizations yet:
  - no parallel execution of independent tasks (`TaskScheduler`);
  - no fusion: `Sum` terms written in place, the negation absorbed into `addForce`, one traversal for aM + bB + cK;
  - no reuse of dead vectors;
  - invalidation uses an O(n) dependency walk per assignment;
  - the expressions are rebuilt each time step.
- **Invalidation is explicit.** Changes made to the scene outside the program (by another component) are not detected. A future version could watch the Data counters of the bound vectors.

---

## 10. File map

| File | Contents |
|---|---|
| `Expressions.h` | umbrella header: include this one |
| `Expression.h/.cpp` | IR: `Space`, `Op`, `Node`, `Graph` (hash-consing, canonicalization, `substitute`), handles `Scalar` / `Field` / `LinOp`, arithmetic, `retract`, `substitute` |
| `Formula.h/.cpp` | readable formulas (`formula`) and the naming shared with `executionPlan` (`FormulaWriter`) |
| `Rules.h/.cpp` | the differentiation rule table, `DiffOptions`, `MissingRulePolicy` |
| `Differentiation.h/.cpp` | `grad`, `jvp`, `vjp`, `transpose`: forward and reverse sweeps |
| `Context.h/.cpp` | variables, `potential`, `metric`, `project`, built from a `MappingGraph` |
| `Program.h/.cpp` | evaluation: storage, scheduling, lowering to component calls, caching, `assign`, `executionPlan`, `describe` |
| `LinearSystem.h/.cpp` | lowering of an operator to a SOFA `LinearSolver` |
| `../../../../test/ExpressionBasics_test.cpp` | small tests, one concept each, on a single state: **start here** |
| `../../../../test/Expression_test.cpp` | tests on a mapped scene (`X --SquareMapping--> Y`), checked against analytic values |

---

## 11. Glossary

| Word | Meaning |
|---|---|
| assign | write the value of an expression into a variable (`Program::assign`) |
| atomic operation | one call of a component method or one vector operation, as listed by `executionPlan` |
| bound variable | a variable stored in vectors of the scene (positions, velocities, forces) |
| cotangent | a force-like vector: it measures tangents (force × velocity = power) |
| DAG | directed acyclic graph: the structure of an expression |
| damping | B = −∂g/∂r, the derivative of the forces with respect to velocities |
| expression | a description of a computation (`Scalar`, `Field`, `LinOp`), evaluated only on demand |
| field | a point, tangent or cotangent of the scene, with a value on each state concerned |
| forward mode (JVP) | differentiation that pushes a tangent from the inputs to the output: J t |
| geometric stiffness | derivative of Jᵀ f with respect to x for a nonlinear mapping |
| gradient | g = ∂E/∂x; the negated force (generalized to forces without energy) |
| Hessian | H = ∂g/∂x; the negated stiffness |
| hash-consing | building identical nodes only once, so they are shared |
| IR | intermediate representation: the internal DAG of nodes |
| Jacobian | J = ∂y/∂x for a mapping y = phi(x) |
| lazy evaluation | computing a value only when it is requested |
| linear operator (`LinOp`) | maps a tangent t to A t; may be assembled or matrix-free |
| linearization | data a component computes in one call and reuses in its derivative calls; also the point at which derivatives are taken |
| lowering | translation of an IR operation into calls of SOFA components |
| mapped state | a state computed from other states by a mapping |
| mapping | a component computing child positions from parent positions: y = phi(x) |
| mapping graph | the graph of states connected by mappings |
| matrix-free | applying an operator without building its matrix |
| metric | M, the mass operator (tangent → cotangent) |
| missing rule | a derivative the components cannot provide; throws unless neglected |
| owned variable | a variable stored in vectors allocated by the program |
| point | a configuration (positions); moved only by retraction |
| potential | E, the sum of all force fields through the mappings |
| projection | P, removes the directions forbidden by projective constraints |
| pullback | transport of a cotangent from a child to its parent: Jᵀ c (`applyJT`) |
| pushforward | transport of a tangent from a parent to its child: J t (`applyJ`) |
| rate | r, a tangent on which a scalar function may depend (usually the velocity) |
| residual | the quantity a solver cancels, e.g. R(v) for backward Euler |
| retraction | x ⊕ t: a point moved along a tangent |
| reverse mode (VJP) | differentiation that pulls a cotangent from the output to the inputs: Jᵀ c |
| root state | a state not computed from another one; holds the unknowns |
| scalar function | psi(y; r): a force field seen as a function giving an energy |
| seed | the input variable of a `LinOp` (`dx`, `dv`, ...) |
| stiffness | K = −H, the derivative of the forces with respect to positions |
| substitute | replace a variable by an expression in another expression |
| tangent | a velocity-like vector: a small motion from a point |
| variable | a named input of expressions, bound or owned |
