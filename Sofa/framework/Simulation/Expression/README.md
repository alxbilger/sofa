# The expression library

`sofa::simulation::expression`: module `Sofa.Simulation.Expression`, header `<sofa/simulation/expression/Expressions.h>`.

To use it in a component, link to the module:

```cmake
sofa_find_package(Sofa.Simulation.Expression REQUIRED)
target_link_libraries(${PROJECT_NAME} PUBLIC Sofa.Simulation.Expression)
```

and add `sofa_find_package(Sofa.Simulation.Expression QUIET REQUIRED)` to the `Config.cmake.in` file of the component. The integration schemes of `Sofa.Component.IntegrationScheme.Backward` are examples.

This guide assumes no prior knowledge of the library, of automatic differentiation, or of the internals of SOFA solvers. Section 1 explains the problem and introduces every concept and word used afterwards. If you already know them, you can jump to [section 3](#3-the-four-objects-of-the-library). To learn by doing, start with the [tutorial](#4-tutorial-learning-the-library-in-seven-lessons).

---

## Contents

1. [Why this library?](#1-why-this-library)
2. [Background: the concepts and the vocabulary](#2-background-the-concepts-and-the-vocabulary)
3. [The four objects of the library](#3-the-four-objects-of-the-library)
4. [Tutorial: learning the library in seven lessons](#4-tutorial-learning-the-library-in-seven-lessons)
5. [Usage guide](#5-usage-guide)
6. [Inspecting: formulas, plans and tasks](#6-inspecting-formulas-plans-and-tasks)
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
namespace expression = sofa::simulation::expression;

expression::Context context(mappingGraph);
auto x = context.point();                  // the positions of the scene
auto E = context.potential(x);             // the total energy: nothing is computed yet
auto g = expression::gradient(E, x);       // its gradient (g = -forces)
auto H = expression::gradient(g, x);       // its Hessian (H = -stiffness), computed by the library

expression::Program program(context);
SReal energy = program.evaluate(E);    // now the components are called
```

The library:

- **derives** the derivatives automatically (`gradient`), so you never write a stiffness or a chain rule by hand;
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

Iterative solvers such as conjugate gradient (`CGLinearSolver`) only need products `A t`, so they can work matrix-free. Direct solvers (`SparseLDLSolver`) need the matrix. The library gives operators (`LinearOperator`) that work in both cases, and the user of the library doesn't need to know which one is used.

### 2.6 Expressions and lazy evaluation

An **expression** is a description of a computation, not its result. Writing

```cpp
auto g = expression::gradient(E, x);
```

computes nothing: it builds a small graph saying "g is the gradient of E with respect to x". The actual computation happens later, when a program runs a statement using it (`program.assign`, `program.evaluate`, ...). This is **lazy evaluation**.

The graph of an expression is a **DAG** (directed acyclic graph): each **node** is an operation (call a mapping, add two vectors, ...), and its edges point to its **inputs**. The same sub-expression appears only once and is computed only once, even if it is used several times.

Benefits:

- the library sees the whole computation before running it, so it can order the calls, share values, use few vectors, and differentiate;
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
| `Scalar`, `Field`, `LinearOperator` | Expressions: a number, a field (point, tangent or cotangent), a linear operator. | no | no |
| `Program` | Runs statements on expressions: compiles them into a plan, allocates vectors, calls the components in the right order, writes values into variables. | **yes** | **yes** |
| `LinearSystem` | Solves `A u = b` for an operator `A` with any SOFA linear solver. | through the solver | yes |

The functions `gradient`, `jacobianVectorProduct`, `vectorJacobianProduct`, `transpose` and `substitute` transform expressions into new expressions; they never compute values.

### 3.1 Context: the symbolic side

A `Context` is built from a `MappingGraph`. It is purely symbolic: it never calls a component. It provides:

- **variables**, the named inputs of expressions (section 5.1);
- `potential(x)` or `potential(x, r)`: the sum of all force fields, composed with the mappings;
- `metric(x)`: the sum of all masses, brought back to the root states;
- `project(f)`: the projective constraints.

### 3.2 Program: the runtime side

A `Program` is created from a `Context`. It is the only object that touches the scene. You give it **statements**, small orders such as "write the value of this expression into this variable":

- `assign(variable, value)` writes the value of an expression into a variable;
- `evaluate(scalar)` computes a number;
- `linearize(A)` prepares the components for an operator (section 5.5).

`program.run({ ... })` runs several statements together. Each statement also exists as a shortcut: `program.assign(f, -g)` is `program.run({ expression::assign(f, -g) })`.

The first time it sees a list of statements, the program **compiles** it into a **plan**: the list of the calls of components and vector operations to execute, with the vectors they need. The plan is kept, so running the same statements again, e.g. at the next time step, compiles and allocates nothing. You can print a plan to see exactly what is executed (section 6).

### 3.3 LinearSystem: solving

A `LinearSystem` connects an operator to a SOFA linear solver. The code is the same whether the solver assembles a matrix (`SparseLDLSolver`) or works matrix-free (`CGLinearSolver`).

### 3.4 Lifetimes

- The `Context` must outlive the `Program` and the `LinearSystem` built from it.
- Expressions keep their graph of nodes alive (through a `shared_ptr`).
- A `Program` keeps its plans and their vectors, and frees the vectors when it is destroyed.
- Keep the `Context`, the expressions and the `Program` from one time step to the next, like a solver keeps its vectors. Rebuild them only when the scene changes: `context.isUpToDate()` tells whether the components of the mapping graph are still the same.

---

## 4. Tutorial: learning the library in seven lessons

This tutorial writes, step by step, the integration scheme of a small scene: two particles joined by a spring. Each lesson adds one idea. At the end, you have a complete implicit Euler time step, in about fifteen lines.

All the code of this tutorial is in `test/Tutorial_test.cpp`, one test per lesson, so it is compiled and checked: you can run it, change it, and print what you want.

**The scene.** Two particles of mass 1, joined by a spring of stiffness 100 and rest length 1. Particle 0 is fixed at the origin. Particle 1 is at `(1.5, 0, 0)`, so the spring is stretched by 0.5, and it moves with velocity `(-1, 0, 0)`. There is no gravity.

```xml
<CGLinearSolver iterations="100" tolerance="1e-20" threshold="1e-20"/>
<MechanicalObject name="particles" template="Vec3" position="0 0 0  1.5 0 0" velocity="0 0 0  -1 0 0"/>
<UniformMass name="mass" vertexMass="1"/>
<SpringForceField name="spring" spring="0 1 100 0 1"/>   <!-- particles 0 and 1, stiffness 100, damping 0, rest length 1 -->
<FixedProjectiveConstraint indices="0"/>
```

Every lesson starts from the mapping graph of this scene, the description of its states and mappings that the library reads:

```cpp
namespace expression = sofa::simulation::expression;

sofa::simulation::MappingGraph mappingGraph;
mappingGraph.build(root.get());
```

### Lesson 1: the energy of the scene

```cpp
expression::Context context(mappingGraph);

const auto x = context.point();      // the positions of the scene
const auto E = context.potential(x); // the total energy: nothing is computed yet

expression::Program program(context);
const SReal energy = program.evaluate(E); // calls getPotentialEnergy on the spring and the mass
```

`energy` is 12.5 (= ½ · 100 · 0.5²).

There are two sides in this code:

- the `Context` builds **expressions**: `x` and `E` are descriptions of values, not values. Building them calls no component;
- the `Program` **computes** them: `evaluate` calls the components.

An expression can be printed as a formula:

```cpp
std::cout << expression::formula(E);
```
```
E = mass(x) + spring(x)
```

The mass appears too: in SOFA, a mass is also a force field (gravity). Its energy is 0 here.

### Lesson 2: the forces

The force is minus the gradient of the energy. The library differentiates the energy for you:

```cpp
const auto g = expression::gradient(E, x); // the gradient of the energy: g = -forces
const auto f = context.cotangent("f");     // the forces of the scene

expression::Program program(context);
program.assign(f, -g); // calls addForce on the spring and the mass
```

After `assign`, the force vector of the scene holds `(50, 0, 0)` on particle 0 and `(-50, 0, 0)` on particle 1, as if the forces had been computed by a classical solver.

```
g = grad spring(x) + grad mass(x)
```

Two new things:

- `x` and `f` are **variables**: the inputs and the outputs of the computations. `context.point()` is bound to the positions of the scene, `context.cotangent("f")` to its forces. Positions are *points*, forces are *cotangents* (section 2.2).
- `assign(variable, value)` writes the value of an expression into a variable.

### Lesson 3: moving the scene

```cpp
const auto x = context.point();
const auto v = context.tangent(); // the velocities of the scene

expression::Program program(context);
program.assign(x, expression::retract(x, h * v)); // x <- x + h v
```

With `h = 0.1`, particle 1 moves to `x = 1.4`.

A point is moved along a tangent with `retract`: `retract(x, t)` is `x + t` for positions, and the right operation for rotations (section 2.2). When the positions of the scene are assigned, the library also updates the mapped states, through the mappings (there is none in this scene).

The right-hand side of `assign` reads `x`, the variable it writes: the library computes the new value first, then writes it.

### Lesson 4: operators

The derivative of the gradient is the Hessian. It is not a vector: it is a **linear operator**, which turns a tangent (a small motion) into a cotangent (a change of force).

```cpp
const auto H = expression::gradient(g, x); // the Hessian: a LinearOperator, H = -stiffness
const auto M = context.metric(x);          // the mass

expression::Program program(context);
const SReal curvature = program.evaluate(expression::dot(H(v), v)); // v^T H v
const SReal kineticEnergy = 0.5 * program.evaluate(expression::dot(M(v), v));
```

`curvature` is 100 (the stiffness of the spring, along its direction), `kineticEnergy` is 0.5.

- `H(v)` **applies** the operator to a field: the result is a field (a cotangent), still not computed.
- `dot(c, t)` pairs a cotangent with a tangent and gives a number, like a force and a velocity give a power.
- No matrix was built: `H(v)` is computed by `addDForce`, after `addForce`.

```
H(dx) = hess spring(x) dx + hess mass(x) dx
M(dt) = M_mass(x) dt
```

### Lesson 5: running statements together

Each call of the program is a **run**, and each run computes all it needs. Here the gradient is computed twice:

```cpp
program.assign(f, -g);
const SReal squaredNormAlone = program.squaredNorm(g); // computes g again
```

To compute it once, give the program a list of **statements**, run together:

```cpp
const expression::Statements statements { expression::assign(f, -g), expression::evaluate(expression::squaredNorm(f)) };
program.run(statements);
const SReal squaredNorm = program.value(expression::squaredNorm(f));
```

`assign`, `evaluate` (and `linearize`, next lesson) are the three statements. `program.assign(f, -g)` is a shortcut for `program.run({ expression::assign(f, -g) })`.

The first time a list of statements is run, the program **compiles** it into a **plan**, the list of the calls it makes. You can print it:

```cpp
std::cout << expression::toString(program.plan(statements));
```
```
f <- -(grad spring(x) + grad mass(x))
s1 = |f|^2
    1. resetVec(zero_particles)
    2. resetVec(f)
    3. spring.addForce(f: f, x: x, v: zero_particles)
    4. mass.addForce(f: f, x: x, v: zero_particles)
    5. s1 = vDot(f, f)
  where
    zero_particles = 0
  5 tasks, 2 component calls, 1 temporary vector (particles: 1)
```

The forces are computed once, directly in the force vector `f`, and the norm is computed from `f`. The plan is kept: running the same statements again (at the next time step) compiles nothing. Section 6 explains how to read a plan.

### Lesson 6: solving a linear system

One step of the implicit Euler method (the method of `EulerImplicitSolver`) solves

  (M + h² H) dv = −h (g + h H v)

for the change of velocity `dv`. In the library, this is written as it reads:

```cpp
const auto A = M + h * h * H;
const auto b = context.newCotangent("b"); // owned by the program
const auto dv = context.newTangent("dv");

expression::Program program(context);
expression::LinearSystem system(program, A, linearSolver);

program.run({ expression::assign(b, context.project(-h * (g + h * H(v)))), expression::linearize(A) });
system.assemble();
system.solve(b, dv);

program.run({ expression::assign(v, v + dv) });
```

The velocity of particle 1 becomes −3; particle 0 stays fixed.

- `b` and `dv` are variables **owned by the program**: temporary vectors of the solver, not vectors of the scene.
- `context.project` applies the projective constraints: the fixed particle gets no force and no motion.
- `linearize(A)` prepares the components for `A` (they compute their stiffness at `x`). It is run with the right-hand side, which needs the same data, so that it is computed once.
- `LinearSystem` gives `A` to any SOFA linear solver. Here `CGLinearSolver` works matrix-free; with `SparseLDLSolver`, which assembles a matrix, the code is the same.

```
A(seed) = M_mass(x) seed + 0.01*(hess spring(x) seed + hess mass(x) seed)
```

### Lesson 7: a time step, run many times

A solver builds its expressions once, and runs them at each time step:

```cpp
// built once, e.g. in the init() of the solver
expression::Context context(mappingGraph);
const auto x = context.point();
const auto v = context.tangent();
const auto g = expression::gradient(context.potential(x), x);
const auto H = expression::gradient(g, x);
const auto A = context.metric(x) + h * h * H;
const auto b = context.newCotangent("b");
const auto dv = context.newTangent("dv");

expression::Program program(context);
expression::LinearSystem system(program, A, linearSolver);

const expression::Statements rightHandSide { expression::assign(b, context.project(-h * (g + h * H(v)))),
                                             expression::linearize(A) };
const expression::Statements update { expression::assign(v, v + dv),
                                      expression::assign(x, expression::retract(x, h * v)) };

// at each time step
program.run(rightHandSide);
system.assemble();
system.solve(b, dv);
program.run(update);
```

This is a complete implicit Euler scheme: the test runs three steps and compares them with the same computation done by hand on the elongation of the spring. In `update`, the second statement reads `v` after the first one wrote it: the statements of a run are executed in order.

Keep the `Context`, the expressions and the `Program` from one step to the next: the plans are compiled at the first step only. If the scene changes (e.g. a component is added), `context.isUpToDate()` returns false: build them again.

### Going further

- Section 5 lists all the expressions and the statements.
- Section 6 shows how to read formulas and plans, to see what is computed and how.
- Section 7 writes a Newton method for the backward Euler scheme, where the forces are evaluated at the end of the step: it uses `substitute` to write the residual as a function of the velocity.
- `test/ExpressionBasics_test.cpp` has one small test per feature of the library.

---

## 5. Usage guide

### 5.1 Variables

A **variable** is a named input of expressions. It is either **bound** to vectors of the scene, or **owned** by the program:

```cpp
auto x  = context.point("x", xResult);   // bound to a vector of the scene (default: vec_id::position)
auto v  = context.tangent("v", vResult); // bound to a vector of the scene (default: vec_id::velocity)
auto f  = context.cotangent("f");        // bound to a vector of the scene (default: vec_id::force)
auto x0 = context.newPoint("x0");        // owned by the Program, zero until assigned
auto dv = context.newTangent("dv");      // owned by the Program, zero until assigned
```

- Bound variables are how the solver reads and writes the scene: other components (collision, rendering) see these vectors.
- Owned variables are temporary storage of the solver (the state at the beginning of the step, a correction, ...).

Variables live on the **root states**. Values on the mapped states are derived by the library through the mappings.

Variables are identified by their name within a `Context`: two calls with the same name return the same variable.

### 5.2 Building expressions

| Expression | Type | Meaning |
|---|---|---|
| `context.potential(x)`, `context.potential(x, r)` | `Scalar` | E(x; r) = Σₖ ψₖ(φₖ(x); Jₖ(x) r): sum of the force fields, through the mappings |
| `expression::gradient(E, x)` | `Field` (cotangent) | gradient g = ∂E/∂x (= −forces) |
| `expression::gradient(g, x)` | `LinearOperator` | Hessian H = ∂g/∂x (= −stiffness) |
| `expression::gradient(g, r)` | `LinearOperator` | ∂g/∂r (= −damping) |
| `context.metric(x)` | `LinearOperator` | metric M(x) = Σₖ Jₖᵀ Mₖ Jₖ (mass) |
| `A(t)` | `Field` | applies an operator to a field |
| `a + b`, `a - b`, `-a`, `s * a` | same type | linear combinations of scalars, fields and operators |
| `expression::retract(x, t)` | `Field` (point) | x ⊕ t: a point moved along a tangent |
| `expression::dot(c, t)` | `Scalar` | ⟨c, t⟩: a cotangent applied to a tangent, e.g. a work (force × displacement) or a power (force × velocity). The order of the arguments does not matter; two tangents or two cotangents cannot be paired (that would need a metric) |
| `expression::squaredNorm(u)` | `Scalar` | Euclidean squared norm of a tangent or a cotangent, e.g. for a convergence test; it has no derivative (it depends on the coordinates): use `dot` in a scalar to differentiate |
| `expression::substitute(e, var, value)` | same type | `e` where `var` is replaced by `value` |
| `context.project(f)` | `Field` | projection onto the admissible directions (projective constraints) |
| `expression::jacobianVectorProduct`, `expression::vectorJacobianProduct`, `expression::transpose` | | forward product, reverse product, transposed operator |

`substitute` is how a solver expresses that a variable depends on another. Write a residual with a point variable `x`, then make the point a function of the unknown `v`:

```cpp
auto R  = M(v - v0) / h + g;                                // written in terms of x
auto Rv = expression::substitute(R, x, expression::retract(x0, h * v)); // now a function of v only
auto A  = expression::gradient(Rv, v);                                // includes dx/dv = h through the retraction
```

### 5.3 Missing rules

Some derivatives are not provided by the components: third derivatives, ∂M/∂x (the derivative of the mass with respect to positions), or the derivative of a mapped rate with respect to the point. By default, asking for one throws `MissingRuleError`, so that no approximation is ever made silently. SOFA solvers usually neglect these terms. To accept this explicitly, and get the list of what was dropped:

```cpp
sofa::type::vector<std::string> neglected;
auto H = expression::gradient(g, x, { expression::MissingRulePolicy::Neglect, &neglected });
```

### 5.4 Running statements

```cpp
expression::Program program(context);
program.mechanicalParams().setDt(dt);   // parameters forwarded to the components

program.run({ expression::assign(f, -g),                      // writes the forces into vec_id::force
              expression::assign(b, context.project(-R)),         // the right-hand side
              expression::evaluate(expression::squaredNorm(b)) });  // a number
SReal res = program.value(expression::squaredNorm(b));        // read after the run
```

The shortcuts run a single statement:

```cpp
SReal e = program.evaluate(E);          // run({ evaluate(E) }), and its value
SReal n = program.squaredNorm(b);       // evaluate(squaredNorm(b))
program.assign(x, expression::retract(x0, h * v));
```

What a run does:

1. it runs the statements **in order**;
2. a value used by several statements of the run is computed **once**;
3. `assign(variable, value)` writes the value into the vectors of the variable. If the variable is a point or a tangent of the scene, the value is also **propagated to the mapped states** (pushforward), so that the other components see a consistent scene;
4. a value depending on a variable assigned earlier in the run is computed again after the assignment.

Between two runs, nothing is kept, except the linearizations (section 5.5): each run computes what it needs. This makes the program simple to reason about: **what you run is what is computed**. To share a value between two statements, put them in the same run.

The plan of a list of statements is compiled the first time, and reused when the same statements are run again. Statements are compared by the expressions they contain, so build the expressions once (e.g. in the constructor of a solver), not at each time step.

### 5.5 Solving linear systems

```cpp
expression::LinearSystem system(program, A, l_linearSolver.get());
program.run({ expression::assign(b, rhs), expression::linearize(A) });
system.assemble();          // the solver builds its system (matrix or matrix-free)
system.solve(b, dv);        // dv <- A^-1 b ; b is a cotangent variable, dv a tangent variable
```

**Linearizing.** Components keep data computed in one call for later calls: a force field computes its forces at `x` in `addForce`, then `addDForce` reuses them; a mapping computes its Jacobian in `apply`, then `applyJ` and `applyJT` reuse it. Before `A` is applied, the components must hold the data of the point where `A` is taken. This is what `linearize(A)` does. Run it with the statements computing the forces: they prepare the components at the same time, so nothing is computed twice. `assemble()` and `program.apply(A, in, out)` linearize `A` themselves if no run did it since its variables were last assigned.

SOFA linear solvers understand operators of the form **A = m M + b B + k K**: a combination of mass, damping and stiffness, with one factor per kind shared by all components. The library recognizes this structure in the expression of `A` and finds the factors m, b and k. If `A` doesn't fit, the constructor throws and names the term that doesn't fit.

Two requirements:

- **Projection.** The projective constraints are applied by the linear system. An outer `project` in `A` is accepted, and `rhs` should be projected with `context.project`.
- **Linearization point in the scene.** The **linearization point** is the point (and rate) at which the derivatives in `A` are taken. Components assemble their matrices at their current state, so this point must be a variable of the scene (e.g. `x = context.point(...)`), and `A` must be written in terms of it. Otherwise `assemble()` throws.

---

## 6. Inspecting: formulas, plans and tasks

There are three views of a computation, for three questions:

| Call | Shows |
|---|---|
| `expression::formula(e, "name")` | **what** is computed, in mathematical notation |
| `toString(program.plan({ statements }))` | **how** it is computed: the calls of components and the vector operations, in the order they are executed, with their arguments and factors |
| `tasksToString(program.plan({ statements }))` | **in which order** it must be computed: for each operation, the operations it must wait for (section 6.3) |

`program.numberOfComponentCalls()` counts the calls of component methods so far: use it, for example, to check that a value is computed only once.

All outputs are ASCII, so they can go in any log. `NewtonBackwardEulerIntegrationScheme` prints the formulas of its residual and its Newton operator when `printLog` is on.

The examples below use the scene of section 2.1 (`X --phi--> Y`, force fields `psi1` on X and `psi2` on Y) and the Hessian `H = gradient(gradient(potential(x), x), x)`.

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

### 6.2 `plan`: the operations executed

The plan of `program.run({ expression::assign(f, H(v)) })`, as printed by `expression::toString(program.plan({ expression::assign(f, H(v)) }))`:

```
f <- J_phi(x)^T hess psi2(y) v_y + dJ_phi(x)^T[grad psi2(y)] v + hess psi1(x) v
  where
    y   = phi(x)
    v_y = J_phi(x) v
    1. phi.apply(out: y, in: x)
    2. resetVec(zero_y)
    3. phi.applyJ(out: v_y, in: v)
    4. resetVec(g_psi2)
    5. psi2.addForce(f: g_psi2, x: y, v: zero_y)
    6. vOp(g_psi2 = -g_psi2)
    7. resetVec(c1)
    8. psi2.addDForce(df: c1, dx: v_y, x: y, v: zero_y, kFactor: -1, bFactor: 0)
    9. phi.updateK(childForce: g_psi2)
   10. resetVec(zero_x)
   11. resetVec(g_psi1)
   12. psi1.addForce(f: g_psi1, x: x, v: zero_x)
   13. resetVec(f)
   14. phi.applyJT(out: f, in: c1)
   15. phi.applyDJT(out: f, childForce: g_psi2, dx: v, kFactor: 1)
   16. psi1.addDForce(df: f, dx: v, x: x, v: zero_x, kFactor: -1, bFactor: 0)
  where
    y      = phi(x)
    zero_y = 0
    v_y    = J_phi(x) v
    g_psi2 = grad psi2(y)
    c1     = hess psi2(y) v_y
    zero_x = 0
    g_psi1 = grad psi1(x)
  16 tasks, 9 component calls, 6 temporary vectors (x: 2, y: 4)
```

How to read it:

- First, the statement, with its formula.
- Then the **tasks**, in the order they are executed. Each one is a call of a component method (`apply`, `addForce`, `addDForce`, `applyJT`, ...) with its arguments and factors, or a vector operation (`resetVec` sets a vector to zero, `vOp` combines vectors, `propagate` pushes a point or a tangent to the mapped states).
- Then the vectors used by the tasks, with what they contain. A vector named like a variable (`x`, `v`, `f`) is the vector of this variable.
- Last, a summary. The temporary vectors are allocated once, per state, and shared by all the plans of the program; a vector is reused when the value it held is no longer needed.

What it shows:

- **The order of the calls.** Components keep data computed in one call for later calls. `addDForce` of `psi2` (8.) reuses what its `addForce` (5.) computed at `y`; `applyJ` (3.) uses the Jacobian computed by `apply` (1.). `psi1.addForce` (12.) is called only to prepare `psi1.addDForce` (16.): its result is not used.
- **No useless copies.** The three terms of `H v` are added directly into `f` (14., 15., 16.): no vector is allocated for the terms, and they are not summed afterwards.
- **The signs.** They follow the conventions of section 2.4: `addForce` adds −gradient, so its result is negated (6.); `addDForce` with `kFactor = -1` adds `+H v`.

### 6.3 `tasksToString`: from an expression to a list of tasks

The plan runs its tasks one after the other. Many of them do not depend on each other, and could run at the same time on different threads, like the tasks of a task-based library (e.g. Taskflow). To do that, one needs to know, for each task, which tasks must be finished before it starts. The compiler computes it: each task comes with the tasks it **waits for**.

**From an expression to tasks, in three steps:**

1. **The expression** says what to compute: `f <- -(grad mass(x) + grad psi(x))`.
2. **The plan** (section 6.2) lists the operations that compute it, in an order that works.
3. **The tasks** keep only the order that matters. Each operation reads some things and writes others (vectors, scalars, the internal data of a component). Task B waits for an earlier task A in three cases:
   - B **reads** what A **writes**: B needs the result of A;
   - B **writes** what A **reads**: B must not overwrite a value before A has read it;
   - both **write** the same thing: the final value must be the one of B.

   Two more rules:
   - **The calls of a component keep their order.** A component can keep data from one call to the next: e.g. `addForce` computes the stiffness that `addDForce` uses.
   - **Variables sharing a vector are the same thing.** For example, `x` and `position` can both be bound to the position vector of the scene.

Only the direct waits are printed: if B waits for A and C waits for B, C does not list A.

The **stages** summarize the result. Stage 1 holds the tasks that wait for nothing, stage 2 the tasks that only wait for stage 1, and so on. All the tasks of a stage could run at the same time. The number of stages is the length of the longest chain of tasks: with enough threads, it is the number of steps needed.

The examples below use the scenes of the tests (`ExpressionBasics_test.cpp`, `Expression_test.cpp`). The printed text is what `tasksToString(plan)` returns; the sentences translate it.

#### Example 1: two forces added into the same vector

```cpp
expression::tasksToString(program.plan({ expression::assign(f, -gradient(context.potential(x), x)) }))
```

```
f <- -(grad mass(x) + grad psi(x))
    1. resetVec(zero_x)
    2. resetVec(f)
    3. mass.addForce(f: f, x: x, v: zero_x)   after 1, 2
    4. psi.addForce(f: f, x: x, v: zero_x)    after 3
  4 tasks in 3 stages:
    stage 1: 1, 2
    stage 2: 3
    stage 3: 4
```

In English:

1. Set the vector `zero_x` to zero. *(It waits for nothing.)*
2. Set the force vector `f` to zero. *(It waits for nothing: tasks 1 and 2 can run at the same time.)*
3. When `zero_x` and `f` are ready (tasks 1 and 2), ask the mass to add its force (gravity) at `x` into `f`.
4. When the mass has added its force (task 3), ask the force field `psi` to add its force at `x` into `f`.

Why does 4 wait for 3? Both add into `f`. The order of a sum does not matter mathematically, but it changes the rounding of floating-point numbers. Keeping the order of the plan keeps the results identical to a run on one thread. To run 3 and 4 at the same time, each force would need its own vector, summed afterwards: more memory, and results that differ in the last digits.

#### Example 2: two names for the same vector

`velocity` and `v` are two variables bound to the same vector of the scene (the velocity). `v0` and `w` are vectors owned by the program.

```cpp
expression::tasksToString(program.plan({ expression::assign(v0, velocity), expression::assign(v, 2 * w) }))
```

```
v0 <- velocity
v <- 2*w
    1. vOp(v0 = velocity)
    2. vOp(v = 2*w)                          after 1
    3. propagate(v)   to the mapped states   after 2
  3 tasks in 3 stages:
    stage 1: 1
    stage 2: 2
    stage 3: 3
```

In English:

1. Copy the velocity into `v0`.
2. When the velocity has been copied (task 1), write `2 w` into `v`.
3. When `v` is written (task 2), push the new velocity to the mapped states.

Task 2 does not read anything task 1 writes, but `v` *is* the velocity. Writing it before task 1 has copied it would copy the new value instead of the old one. This is the pattern of a time step: the scheme saves the state of the beginning of the step (`x0`, `v0`), then overwrites it.

#### Example 3: two branches through a mapping

The scene of section 2.1: the mapping `phi` maps X to Y, the force field `psi1` acts on X and `psi2` on Y. The statement computes the Hessian applied to `v` (the plan is the one of section 6.2).

```
f <- J_phi(x)^T hess psi2(y) v_y + dJ_phi(x)^T[grad psi2(y)] v + hess psi1(x) v
  where
    y   = phi(x)
    v_y = J_phi(x) v
    1. phi.apply(out: y, in: x)
    2. resetVec(zero_y)
    3. phi.applyJ(out: v_y, in: v)                                                 after 1
    4. resetVec(g_psi2)
    5. psi2.addForce(f: g_psi2, x: y, v: zero_y)                                   after 1, 2, 4
    6. vOp(g_psi2 = -g_psi2)                                                       after 5
    7. resetVec(c1)
    8. psi2.addDForce(df: c1, dx: v_y, x: y, v: zero_y, kFactor: -1, bFactor: 0)   after 3, 5, 7
    9. phi.updateK(childForce: g_psi2)                                             after 3, 6
   10. resetVec(zero_x)
   11. resetVec(g_psi1)
   12. psi1.addForce(f: g_psi1, x: x, v: zero_x)                                   after 10, 11
   13. resetVec(f)
   14. phi.applyJT(out: f, in: c1)                                                 after 8, 9, 13
   15. phi.applyDJT(out: f, childForce: g_psi2, dx: v, kFactor: 1)                 after 14
   16. psi1.addDForce(df: f, dx: v, x: x, v: zero_x, kFactor: -1, bFactor: 0)      after 12, 15
  16 tasks in 7 stages:
    stage 1: 1, 2, 4, 7, 10, 11, 13
    stage 2: 3, 5, 12
    stage 3: 6, 8
    stage 4: 9
    stage 5: 14
    stage 6: 15
    stage 7: 16
```

In English:

1. Apply the mapping `phi` to `x`: this gives `y`, the position on Y.
2. Set `zero_y` to zero.
3. When `phi` has been applied at `x` (1), push `v` to Y: `v_y = J v`. `phi` uses the Jacobian it computed in task 1.
4. Set `g_psi2` to zero.
5. When `y`, `zero_y` and `g_psi2` are ready (1, 2, 4), ask `psi2` to add its force at `y` into `g_psi2`. `psi2` also computes and keeps its stiffness at `y`.
6. When the force is computed (5), negate it: `g_psi2` now holds the gradient of `psi2`.
7. Set `c1` to zero.
8. When `v_y` (3), the stiffness of `psi2` (5) and `c1` (7) are ready, ask `psi2` to add its stiffness times `v_y` into `c1`.
9. When the gradient `g_psi2` is ready (6), and after the previous call of `phi` (3), prepare the geometric stiffness of `phi` for this gradient.
10. Set `zero_x` to zero.
11. Set `g_psi1` to zero.
12. When `zero_x` and `g_psi1` are ready (10, 11), ask `psi1` to add its force at `x` into `g_psi1`. Only its stiffness, computed at the same time, is used later.
13. Set `f` to zero.
14. When `c1` (8), the geometric stiffness of `phi` (9) and `f` (13) are ready, bring `c1` back to X (`Jᵀ c1`) and add it into `f`.
15. After the previous addition into `f` (14), add the geometric stiffness of `phi` times `v` into `f`.
16. When `psi1` has its stiffness (12), and after the previous addition into `f` (15), add the stiffness of `psi1` times `v` into `f`.

What it shows:

- **Two independent branches.** Tasks 10, 11 and 12 (`psi1`, on X) wait for nothing on Y. They could run while `phi` and `psi2` work.
- **Hidden dependencies are kept.** Task 3 reads only `v`, but waits for task 1: `applyJ` uses the Jacobian that `apply` computed. Task 9 waits for task 3 for the same reason: they are two calls of `phi`.
- **The additions into `f` form a chain** (14, 15, 16), as in example 1.
- **Stages.** With enough threads, the 16 tasks take 7 steps. Stage 1 alone holds 7 tasks. The stages are only an indication: a `resetVec` is much cheaper than an `addDForce`.

To draw the graph: `toDot(plan)` returns it in the Graphviz format. The component calls are in bold. Render it with `dot -Tsvg plan.dot -o plan.svg`.

The tasks are not run in parallel yet: the program still runs them in the order of the plan. The dependencies show how much could be gained, and are the first step towards a parallel executor.

---

## 7. Complete example: a Newton backward Euler scheme

`NewtonBackwardEulerIntegrationScheme` (module `Sofa.Component.IntegrationScheme.Backward`) is an integration scheme written only with the library.

**The mathematics.** Backward (implicit) Euler finds the velocity `v` at the end of a time step of length `h`, starting from the position `x₀` and velocity `v₀`:

- the new position is x(v) = x₀ ⊕ h v;
- Newton's second law, M (v − v₀)/h = forces at the new position, gives the **residual** to cancel: R(v) = M (v − v₀)/h + g(x(v), v), plus Rayleigh damping terms r_M M v + r_K H v.

`R(v) = 0` is nonlinear in `v`. **Newton's method** solves it iteratively: at each iteration, solve the linear system `A dv = −R(v)` with `A = ∂R/∂v`, then update `v ← v + dv`. The library derives `A` itself: A = (1/h + r_M) M + ∂g/∂v + (h + r_K) H, up to the neglected terms.

**The code.** Only the residual is written; everything else is derived. The expressions are built once, in a `Model` kept while the scene, the time step and the output vectors do not change:

```cpp
// expressions, built once
x  = context.point("x", xResult);  v  = context.tangent("v", vResult);  f = context.cotangent("f");
x0 = context.newPoint("x0");       v0 = context.newTangent("v0");       dv = context.newTangent("dv");
b  = context.newCotangent("b");

const auto g = expression::gradient(context.potential(x, v), x);
const auto M = context.metric(x);
const auto R = (1 / h) * M(v - v0) + g + rM * M(v) + rK * expression::gradient(g, x, neglect)(v);
xOfV  = expression::retract(x0, h * v);                       // the point, as a function of v
A     = expression::substitute(expression::gradient(expression::substitute(R, x, xOfV), v, neglect), xOfV, x);
force = -g;
rhs   = context.project(-R);
system = std::make_unique<expression::LinearSystem>(program, A, linearSolver);

// time step
program.run({ assign(x0, position), assign(v0, velocity), assign(v, v0), assign(x, xOfV) });
for (each Newton iteration)
{
    program.run({ assign(f, force), assign(b, rhs), linearize(A) });   // forces computed once
    if (program.squaredNorm(b) <= threshold) break;
    system->assemble();
    system->solve(b, dv);
    program.run({ assign(v, v + dv), assign(x, xOfV) });
}
```

`A` is the derivative of `R(x0 ⊕ h v)` with respect to `v`: the chain rule brings the factor `h` of the retraction. Since the scene holds `x = x0 ⊕ h v` after each update, `A` is then written at `x` (the second `substitute`), so that the components are linearized at the state of the scene.

With `printLog`, the component prints (for a force field `fem`, a mass `mass`, h = 0.02 and Rayleigh factors 0.1; the mass also appears as a scalar function because it contributes gravity):

```
R = 0.1*(hess fem(x; v) v + hess mass(x; v) v) + 0.1*M_mass(x) v + grad fem(x; v) + grad mass(x; v) + 50*M_mass(x) (v - v0)
A(dv) = 50.1*M_mass(x) dv + (0.12*hess + d_r grad) fem(x; v) dv + (0.12*hess + d_r grad) mass(x; v) dv
```

Read `A` as `(1/h + r_M) M + (h + r_K) H + B`, with `1/h + r_M = 50.1` and `h + r_K = 0.12`. The terms coming from the Rayleigh damping, from the retraction and from the dependence of the forces on `v` were collected (section 8.1). `(0.12*hess + d_r grad) fem(x; v) dv` is a single call: `fem.addDForce` with `kFactor = -0.12` and `bFactor = -1`. Applying `A` therefore costs three component calls.

The plan of the statements of a Newton iteration, `{ assign(f, force), assign(b, rhs), linearize(A) }`:

```
    1. resetVec(c1)
    2. fem.addForce(f: c1, x: x, v: v)
    3. mass.addForce(f: c1, x: x, v: v)
    4. vOp(c1 = -c1)
    5. vOp(f = -c1)
    6. vOp(t1 = v - v0)
    7. resetVec(c3)
    8. fem.addDForce(df: c3, dx: v, x: x, v: v, kFactor: -0.1, bFactor: 0)
    9. mass.addDForce(df: c3, dx: v, x: x, v: v, kFactor: -0.1, bFactor: 0)
   10. mass.addMDx(f: c3, dx: v, factor: 0.1)
   11. vOp(c3 = c3 + c1)
   12. mass.addMDx(f: c3, dx: t1, factor: 50)
   13. projectResponse(c3)
   14. vOp(b = -c3)
  where
    c1 = grad fem(x; v) + grad mass(x; v)
    t1 = v - v0
    c3 = P (0.1*(hess fem(x; v) v + hess mass(x; v) v) + 0.1*M_mass(x) v + c1 + 50*M_mass(x) t1)
  14 tasks, 7 component calls, 3 temporary vectors (dofs: 3)
```

The forces are computed once (2., 3.), for `f` and for `b`; these calls also linearize the components for `A`, so `linearize(A)` adds no task.

The same code works with `CGLinearSolver` (matrix-free) and `SparseLDLSolver` (assembled). See `examples/Component/IntegrationScheme/Backward/NewtonBackwardEulerIntegrationScheme.scn`. With one Newton iteration, it matches the analytic linearly implicit Euler solution (`NewtonBackwardEulerIntegrationScheme_test`).

### 7.1 The same step as a minimization: `IncrementalPotentialIntegrationScheme`

Newton's method finds a zero of `R`, but nothing tells it whether a step is good: with large time steps and soft materials, a full step can overshoot, invert elements, and the simulation is lost. Backward Euler has a better formulation: the new velocity **minimizes an incremental potential**

Φ(v) = ½ ⟨M (v − v₀), v − v₀⟩ + E(x₀ ⊕ h v)

whose gradient is `h R(v)`. Each Newton step can then be checked: Φ must decrease. If it does not, the step is halved (a **line search**). A step leading to an inverted element is rejected too, since the energy of an inverted element is not a number.

With `dot`, the scheme writes Φ, and the library derives everything else:

```cpp
const auto E = context.potential(x);
const auto M = context.metric(x);
phi = 0.5 * expression::dot(M(v - v0), v - v0) + E;                     // + Rayleigh damping terms
const auto G = expression::gradient(expression::substitute(phi, x, xOfV), v, neglect);  // gradient: h R
A     = expression::substitute(expression::gradient(G, v, neglect), xOfV, x);     // Hessian: symmetric
rhs   = context.project(-expression::substitute(G, xOfV, x));
slope = -1 * expression::dot(b, dv);                                    // derivative of phi along dv
```

With `printLog` (a Neo-Hookean beam, h = 0.04):

```
Phi = FEMMass1(x) + HyperelasticityFEMForceField1(x) + 0.5*<M_FEMMass1(x) t1, t1>
  where
    t1 = v - v0
grad Phi = M_FEMMass1(p1) (v - v0) + 0.04*(grad HyperelasticityFEMForceField1(p1) + grad FEMMass1(p1))
  where
    p1 = x0 (+) 0.04*v
hess Phi(dv) = M_FEMMass1(x) dv + 0.0016*(hess HyperelasticityFEMForceField1(x) dv + hess FEMMass1(x) dv)
```

An iteration:

1. one run computes the forces, the right-hand side `b = -P grad Phi`, the value of Φ, and the linearization of the Hessian;
2. the linear solver solves `A dv = b`;
3. if `dv` does not decrease Φ (`slope ≥ 0`: the Hessian is not positive definite, e.g. a soft material in compression), the system is solved again with `A + μ M`, μ = 0.1, 1, 10...: as μ grows, `dv` goes from the Newton direction to a gradient descent, which always decreases Φ;
4. the line search tries `v = v_start + α dv` for α = 1, ½, ¼... until Φ decreases enough (Armijo condition: by at least 10⁻⁴ of the decrease predicted by the slope). Each trial is a plan compiled once.

Requirement: every force field must compute its potential energy (`getPotentialEnergy`). Several SOFA force fields return 0; `HyperelasticityFEMForceField` and the masses (for gravity) compute it.

See `examples/Component/IntegrationScheme/Backward/IncrementalPotentialIntegrationScheme.scn`: three soft beams with a large time step. Newton with full steps is lost after a few steps, while the incremental potential converges to the same rest position as the reference scheme.

---

## 8. How it is implemented

This section is for those who want to modify the library. It uses some compiler vocabulary: an **IR** (intermediate representation) is the internal data structure describing a computation; a **lowering** translates an operation of the IR into concrete calls.

### 8.1 The IR: a hash-consed DAG (`impl/Graph.h`)

An expression is a DAG of immutable `Node`s, owned by a `Graph`. Each node has:

- an `Operation`:
  - leaves: `Variable`, `Zero`, `Constant`;
  - structural: `Join`, `Sum`, `Scale`, `Retract`, `Project`, `SquaredNorm`, `Dot`;
  - component calls: `Map`, `Pushforward`, `Pullback`, `PullbackDerivative`, `Value`, `Gradient`, `GradientDerivative`, `MetricProduct`;
- a `Space`: `Scalar`, `Point`, `Tangent` or `Cotangent`;
- the states it lives on;
- the component it calls;
- its inputs.

Every component-call node is one call to a virtual method of a component.

**Hash-consing.** The graph keeps a table of its nodes, keyed by (operation, space, component, inputs, states, factors, name). Building a node identical to an existing one returns the existing one. Identical sub-expressions are therefore shared automatically (*common-subexpression elimination*). This is also how a derivative shares the computation of the function it derives: the `Gradient` node inside the Hessian is the same object as the one in `g`.

**Canonicalization.** The builders (`Graph::sum`, `Graph::scale`, ...) simplify as they build:

- `scale(1, n) = n`, `scale(a, scale(b, n)) = scale(ab, n)`, `scale(a, 0) = 0`;
- zeros are dropped from sums;
- like terms are collected: `a n + b n = (a + b) n`, and two derivatives of the gradient of the same force field, at the same point and in the same direction, become one: `a hess psi t + b d_r grad psi t = (a hess + b d_r grad) psi t`, i.e. one call of `addDForce` with a kFactor and a bFactor;
- a nested sum is expanded only if it has a term in common with the rest of the sum; otherwise it is kept, so that a shared sum is computed once (`Graph::collectLikeTerms`);
- linear operations pull scales out of their linear argument, and return zero for a zero argument.

Differentiation therefore produces no trivially redundant terms.

**Hidden state as explicit edges.** Components cache data in one call and reuse it in their derivative calls: a nonlinear mapping computes J in `apply`; a force field caches per-element data in `addForce`. This hidden dependency becomes an explicit **linearization edge**:

- `Pushforward`, `Pullback` and `PullbackDerivative` point to `Map(x)`;
- `GradientDerivative` points to `Gradient(y, r)`.

A linearization edge is never differentiated. The compiler makes sure the component holds this linearization before the call (section 8.5). `PullbackDerivative` also needs `BaseMapping::updateK` with its cotangent: the compiler adds this call.

**Joins.** A field on several states is a `Join` of per-state pieces, e.g. the root positions and the mapped positions. A join costs no copy: it refers to the vectors of its pieces.

### 8.2 Building the scene functions (`Context.cpp`)

The context builds the functions of the scene by walking the mapping graph, in two directions:

- `pushforwardToAllStates` goes from the root states down to the leaves. It gives the point (with `Map` nodes) and a tangent (with `Pushforward` nodes) on every state;
- `pullbackToTheRootStates` goes from the leaves up to the root states. On each mapping, it sums the cotangents of the child states, and pulls them back to the parents with a `Pullback` node.

With them:

- `potential(x, r)` pushes the point and the rate to all the states, adds one `Value` node per force field, on the point and the rate of its states, and sums them;
- `metric(x)` pushes a new tangent variable (the seed) to all the states, adds one `MetricProduct` node per mass, and pulls the products back: Σ Jᵀ M J. It returns a `LinearOperator`.

### 8.3 Differentiation (`impl/Rules.cpp`, `Differentiation.cpp`)

All the calculus is in two functions of `impl/Rules.cpp`, each one a `switch` over the operations:

- `forwardRule(graph, node, inputTangents)` gives the tangent of the output of a node from the tangents of its inputs;
- `reverseRule(graph, node, outputCotangent)` gives the contribution of the cotangent of the output to the cotangent of each input. A contribution which has no rule carries the reason instead (`ReverseRuleContribution::missing`).

The rules are written with other operations of the graph. Notation: `dx` is the tangent of the input x; `w` is the cotangent of the output; `GD⟨a,b⟩` is `GradientDerivative` with the factor a on `hess` and b on `d_r grad`; `s` is the constant cotangent of a scalar.

| operation | forward rule | reverse rule |
|---|---|---|
| `Retract(x, t)` | dx + dt | x ← w, t ← w |
| `Project(u)` | Project(du) | u ← Project(w) |
| `Map(x)` | Pushforward(x, dx) | x ← Pullback(x, w) |
| `Pushforward(x, t)` | Pushforward(x, dt); with respect to x: none | t ← Pullback(x, w) |
| `Pullback(x, c)` | Pullback(x, dc) + PullbackDerivative(x, c, dx) | c ← Pushforward(x, w); x ← PullbackDerivative(x, c, w) |
| `Value(y, r)` | ⟨Gradient(y, r), dy⟩ | y ← s · Gradient(y, r) |
| `Dot(c, t)` | ⟨dc, t⟩ + ⟨c, dt⟩ | c ← s · t, t ← s · c |
| `Gradient(y, r)` | GD⟨1,0⟩(dy) + GD⟨0,1⟩(dr) | y ← GD⟨1,0⟩(w), r ← GD⟨0,1⟩(w) |
| `GradientDerivative⟨a,b⟩(t)` | GD⟨a,b⟩(dt); with respect to y, r: none (third order) | t ← GD⟨a,b⟩(w) |
| `MetricProduct(y, t)` | MetricProduct(y, dt); with respect to y: none | t ← MetricProduct(y, w) |

"none" is a missing rule. Some reverse rules use the symmetry of second derivatives.

The two sweeps of `Differentiation.cpp` only walk the graph and call the rules:

- `forwardSweep` visits the nodes from the inputs to the output, and gives each node its tangent. `gradient(Field, x)` starts it with a new tangent variable `dx#k` (the *seed*), and returns a `LinearOperator`;
- `reverseSweep` visits the nodes from the output to the inputs. Each node sums the contributions it received, and gives a contribution to each of its inputs. `gradient(Scalar, x)` starts it with the cotangent 1.

The nodes which don't depend on the variable of differentiation are skipped (*pruning*). This is why `gradient(g, r)` only keeps the terms depending on the rate.

The rules contain everything a gradient and a Hessian need. A third-order request finds no rule and throws, unless `MissingRulePolicy::Neglect` is used.

### 8.4 Linear operators

A `LinearOperator` is a pair (seed, output): `A(t) = output with seed replaced by t`. The output keeps everything the operator depends on (the linearization point, intermediate cotangents) as other inputs. JAX users will recognize `linearize`.

- **Applying** an operator to a field is a substitution.
- **Linear combinations** (`a*A + b*B`) first give both operators the same seed by substitution, then sum the outputs.
- **`transpose`** runs a reverse sweep on the output with respect to the seed.

### 8.5 Compiling and running statements (`impl/Compiler.cpp`, `impl/Plan.h`, `Program.cpp`)

The work is split in two:

- the **compiler** (`compile` in `impl/Compiler.cpp`) turns statements into a `Plan`: a list of `Task`s and the `Vector`s they use. It knows nothing about memory: vectors are numbers;
- the **executor** (`Program::execute`) runs one task: it is a single `switch`, and the only code of the library calling SOFA.

**Tasks.** Each task is one call of a component method, or one operation on vectors. Its action is named after the SOFA method it calls:

| Action | SOFA call | Computes the node |
|---|---|---|
| `Apply` | `BaseMapping::apply` | `Map` |
| `ApplyJ` | `BaseMapping::applyJ` | `Pushforward` |
| `ApplyJT` | `BaseMapping::applyJT` (adds) | `Pullback` |
| `UpdateK` | `BaseMapping::updateK` | prepares a `PullbackDerivative` |
| `ApplyDJT` | `BaseMapping::applyDJT` (adds, kFactor) | `PullbackDerivative` |
| `AddForce` | `BaseForceField::addForce` (adds −g) | `Gradient` |
| `AddDForce` | `BaseForceField::addDForce` (adds, kFactor = −a, bFactor = −b) | `GradientDerivative⟨a,b⟩` |
| `AddMDx` | `BaseMass::addMDx` (adds, factor) | `MetricProduct` |
| `GetPotentialEnergy` | `BaseForceField::getPotentialEnergy` | `Value` |
| `SetToZero`, `CombineVectors` | `resetVec`, `vOp` on each state | `Zero`, `Sum`, `Scale`, `Retract`, copies |
| `ProjectResponse` | `projectResponse` of the projective constraints | `Project` |
| `PropagateToMappedStates` | `apply`, `applyJ` through the mapping graph | assignment of a point or a tangent of the scene |
| `SquaredNorm`, `Dot` | `vDot` on each state | `SquaredNorm`, `Dot` |
| `SetScalar`, `AddScalar` | scalar arithmetic | scalars |

**Compilation**, in three steps:

1. **Translation** (the class `Compiler`). The statements are translated in order. Each node of an expression is either
   - computed into a vector of its own, by `valueOf(node)`: one `switch` over the operations, a few lines per case. The value is memoized: a node is computed once, until an assignment changes a variable it depends on;
   - or, if it is a sum or a call of a component adding to its output (`addForce`, `addDForce`, `addMDx`, `applyJT`, `applyDJT`) and it is used only once, by a sum, a scale or a projection, **added into the vector of its user** (`computeSumInto`, `addComponentCallInto`). The coefficients of the sum become the factors of the calls (`kFactor`, `factor`). `addForce` adds −g and `applyJT` adds Jᵀc without a factor: a call which can only add its term with the opposite sign is made first, and the vector is negated.

   An assignment computes its value directly in the vector of the variable, unless the value reads this vector (e.g. `x <- x (+) dx`): it is then computed in another vector, and copied.

   **The data the components keep.** A mapping computes its Jacobian in `apply`; a force field its stiffness in `addForce`. Before a call using this data (`applyJ`, `applyJT`, `applyDJT`, `addDForce`), `prepareComponent` checks what the component was last prepared for, and calls `apply` or `addForce` again if it was called at another point in between. `prepareGeometricStiffness` does the same for `updateK`.
2. **Reuse of the temporary vectors.** Each temporary vector gets, on each of its states, a **slot**: a vector of the program. A slot is reused when the value it held is no longer needed. `CompileOptions::reuseTemporaryVectors = false` gives each temporary vector its own slots: more memory, but fewer dependencies between the tasks.
3. **Dependencies** (`impl/Dependencies.cpp`). For each task, the resources it reads and writes, named by a readable text: `"scene vector position of state X (...)"`, `"temporary vector of derivatives 0 of state Y (...)"`, `"component psi (...)"`, `"scalar 2"`. The tasks are visited in order. For each resource, the last task that wrote it and the tasks that read it since are recorded. A task waits for the last writer of everything it uses and, for what it writes, for the readers since. Then the dependencies implied by others are removed. A propagation calls the mappings outside the plan: it is ordered with all the mapping calls of the plan.

**Running.** The vectors are in a `VectorStore` (`impl/VectorStore.h`): the vectors of the variables (of the scene, given to `apply`, or owned by the program), the temporary vectors, shared by all the plans of the program, and the kept vectors of each plan. A run finds the `MultiVecId` of each vector of the plan, then executes the tasks.

**Linearizations between runs.** `linearize(A)` computes the values `A` needs but which don't depend on its seed (e.g. the cotangent read by `applyDJT`): they are *kept* in vectors of their own. The plan applying `A` (`program.apply`, `LinearSystem`) imports them instead of computing them. Each variable has a **version**, increased each time it is assigned. After a run, the program records what each component was left prepared for, and the kept values, with the versions of the variables they were computed with. An operator is applied only if these versions did not change; otherwise it is linearized again.

### 8.6 Lowering an operator to a linear solver (`LinearSystem.cpp`)

A SOFA linear solver knows the operators A = m M + b B + k K. At construction, `LinearSystem` finds the factors m, b and k (`LinearSystem::Factors`: `mass`, `damping`, `stiffness`) in the expression of `A`:

1. `recognizeTerm` walks the output side of `A`, through `Sum`, `Join`, `Scale`, `Project` and `Pullback` (the linear system assembles through the mappings, and applies the projection itself). The product of the scales is the coefficient of the term. It accepts three kinds of terms:
   - `MetricProduct` contributes to the factor of **M**;
   - `GradientDerivative⟨a,b⟩` contributes −a to the factor of **K** and −b to the factor of **B** (the signs of SOFA: K = −H);
   - `PullbackDerivative` contributes to the factor of **K** (geometric stiffness). Its cotangent is recorded: the mapping will need it.

   Any other term throws, with the term that does not fit.
2. `coefficientOfTheSeedIn` walks the input side of each term, through `Scale`, `Pushforward`, `Project` and `Join`, down to the seed. The product of the scales multiplies the coefficient.
3. The factors are added per component. `findTheCommonFactors` checks that all the components having a product of a kind have the same factor: it is the factor passed to the solver.

`rootVariableOf` finds the point (and the rate) at which `A` is linearized, through the `Map` nodes.

`assemble()` then:

1. linearizes `A` (`Program::linearize`), unless a run already did it;
2. sets the mechanical parameters to the vectors of the scene holding the point of the linearization;
3. writes the cotangents of the geometric stiffness into the force vectors of the mapped states (the mappings read them there);
4. calls `LinearSolver::getLinearSystem()->buildSystemMatrix(mechanicalParams)` with (m, b, k).

`solve(b, u)` calls `setSystemSolution`, `setRHS`, `solveSystem` and `dispatchSystemSolution`: the same calls for every solver. `b` and `u` are variables: the solver reads and writes their vectors directly.

---

## 9. Limitations and roadmap

- **Assembly is delegated.** `LinearSystem` lowers to the M/B/K interface of the solvers, so an operator with per-component factors cannot be solved yet. The natural extension is an assembly backend: every operation has a matrix counterpart (`getJs`, `buildStiffnessMatrix`, `buildDampingMatrix`, `buildMassMatrix`, `buildGeometricStiffnessMatrix`). It could reuse `MatrixLinearSystem` for patterns, mapped-matrix projection and parallel contributors.
- **Completeness is not checked.** A component of the graph missing from `A` is still assembled by the solver.
- **Cotangents on mapped states.** `assign` writes the cotangents on the root states only; the mapped states' force vectors are not updated, except for the geometric stiffness.
- **Neglected terms.** ∂M/∂x, the dependence of mapped rates on the point, and third derivatives have no rule. They throw by default and are listed with `Neglect`.
- **Retract** uses an identity differential, which is exact for vector spaces and first-order for rigid frames.
- **Parameters.** `gradient(forces, parameters)` needs a parameter `Variable` kind, operations for the derivatives with respect to parameters, and an extension of the force field API.
- **Performance.** Plans are compiled once, linear combinations are fused into the component calls, and the temporary vectors are reused. Not done yet:
  - no parallel execution of independent tasks: the dependencies are computed (section 6.3), but the executor is sequential;
  - `aM + bB + cK` calls `addMDx` and `addDForce` (with kFactor and bFactor) separately, where SOFA solvers call `addMBKdx` once;
  - like terms are collected only when they are the same node or two derivatives of the same gradient: `M(u) + M(w)` is not rewritten `M(u + w)`;
  - a plan is looked up by its statements, in a map, at each run.
- **Invalidation is explicit.** Changes made to the scene outside the program (by another component) are not detected. A future version could watch the Data counters of the bound vectors.

---

## 10. File map

The module is in `Sofa/framework/Simulation/Expression`. The sources are in `src/sofa/simulation/expression`, in three groups:

- the top folder: the **public API**, what components use;
- `inspection/`: **printing**, to see what is computed and how (formulas, plans, tasks);
- `impl/`: the **implementation** (the nodes of the expressions, the differentiation rules, the compiler). These files are not meant to be included by users: the public headers include what they need.

| File | Contents |
|---|---|
| `Expressions.h` | umbrella header: include this one |
| `Expression.h/.cpp` | handles `Scalar` / `Field` / `LinearOperator`, arithmetic, `retract`, `dot`, `squaredNorm`, `substitute` |
| `Context.h/.cpp` | variables, `potential`, `metric`, `project`, built from a `MappingGraph` |
| `Differentiation.h/.cpp` | `gradient`, `jacobianVectorProduct`, `vectorJacobianProduct`, `transpose`: forward and reverse sweeps; `DifferentiationOptions`, `MissingRulePolicy` |
| `Statement.h/.cpp` | statements: `assign`, `evaluate`, `linearize` |
| `Program.h/.cpp` | runs statements: the plans, the executor (the only code calling SOFA), the versions of the variables and the linearizations |
| `LinearSystem.h/.cpp` | lowering of an operator to a SOFA `LinearSolver` |
| `config.h.in`, `init.h/.cpp` | module configuration (export macro), initialization |
| `inspection/Formula.h/.cpp` | readable formulas (`formula`) and the names of the vectors of a plan (`FormulaWriter`) |
| `inspection/PlanText.h/.cpp` | printing of a plan: `toString`, `tasksToString`, `toDot` |
| `impl/Graph.h/.cpp` | IR: `Space`, `Operation`, `Node`, `Graph` (hash-consing, canonicalization, `substitute`) |
| `impl/Rules.h/.cpp` | the differentiation rule table |
| `impl/Plan.h/.cpp` | the plan: tasks, vectors, dependencies |
| `impl/Compiler.h/.cpp` | statements to plan: the translation of each node into tasks, the reuse of the temporary vectors |
| `impl/Dependencies.h/.cpp` | the order between the tasks of a plan (`dependenciesOf`): what each task waits for |
| `impl/VectorStore.h/.cpp` | the vectors of a program: of the variables, temporary, kept |
| `test/ExpressionBasics_test.cpp` | small tests, one concept each, on a single state: **start here** |
| `test/Tutorial_test.cpp` | the code of the tutorial (section 4), one test per lesson |
| `test/Expression_test.cpp` | tests on a mapped scene (`X --SquareMapping--> Y`), checked against analytic values |

---

## 11. Glossary

| Word | Meaning |
|---|---|
| assign | the statement writing the value of an expression into a variable |
| bound variable | a variable stored in vectors of the scene (positions, velocities, forces) |
| cotangent | a force-like vector: it measures tangents (force × velocity = power) |
| DAG | directed acyclic graph: the structure of an expression |
| damping | B = −∂g/∂r, the derivative of the forces with respect to velocities |
| dependency | task B depends on task A if B must wait for A to finish (B reads what A writes, or writes what A reads or writes) |
| expression | a description of a computation (`Scalar`, `Field`, `LinearOperator`), evaluated only on demand |
| dot product | ⟨c, t⟩, a cotangent applied to a tangent: a number, e.g. a work |
| field | a point, tangent or cotangent of the scene, with a value on each state concerned |
| forward mode (JVP) | differentiation that pushes a tangent from the inputs to the output: J t |
| geometric stiffness | derivative of Jᵀ f with respect to x for a nonlinear mapping |
| gradient | g = ∂E/∂x; the negated force (generalized to forces without energy) |
| Hessian | H = ∂g/∂x; the negated stiffness |
| hash-consing | building identical nodes only once, so they are shared |
| incremental potential | a scalar whose minimum is the solution of a time step, e.g. Φ(v) for backward Euler |
| IR | intermediate representation: the internal DAG of nodes |
| Jacobian | J = ∂y/∂x for a mapping y = phi(x) |
| lazy evaluation | computing a value only when a statement needs it |
| linear operator (`LinearOperator`) | maps a tangent t to A t; may be assembled or matrix-free |
| linearization | data a component computes in one call and reuses in its derivative calls; also the point at which derivatives are taken |
| line search | reducing a Newton step until a merit function (here Φ) decreases enough |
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
| plan | the tasks executing a list of statements, with their vectors; compiled once, run many times |
| pullback | transport of a cotangent from a child to its parent: Jᵀ c (`applyJT`) |
| pushforward | transport of a tangent from a parent to its child: J t (`applyJ`) |
| rate | r, a tangent on which a scalar function may depend (usually the velocity) |
| residual | the quantity a solver cancels, e.g. R(v) for backward Euler |
| retraction | x ⊕ t: a point moved along a tangent |
| reverse mode (VJP) | differentiation that pulls a cotangent from the output to the inputs: Jᵀ c |
| root state | a state not computed from another one; holds the unknowns |
| rule | the derivative of one operation, written with other operations (`forwardRule`, `reverseRule`) |
| scalar function | psi(y; r): a force field seen as a function giving an energy |
| seed | the input variable of a `LinearOperator` (`dx`, `dv`, ...) |
| stage | the tasks that only wait for tasks of the previous stages: they could run at the same time |
| statement | an order given to a program: `assign`, `evaluate` or `linearize` |
| stiffness | K = −H, the derivative of the forces with respect to positions |
| substitute | replace a variable by an expression in another expression |
| tangent | a velocity-like vector: a small motion from a point |
| task | one call of a component method or one operation on vectors, in a plan, with the tasks it waits for; independent tasks could run in parallel |
| variable | a named input of expressions, bound or owned |
