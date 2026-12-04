/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#pragma once

#include <sofa/simulation/expression/Context.h>
#include <sofa/core/MechanicalParams.h>
#include <sofa/simulation/VectorOperations.h>

#include <unordered_map>

namespace sofa::simulation::expression
{

class LinearSystem;

/**
 * @brief Lowers expressions to calls of component methods, and evaluates them on demand.
 *
 * It is the facade between the expressions and the vectors of the scene: a user of the library
 * only manipulates expressions and variables, never vector identifiers.
 *
 * Storage:
 * - a variable bound to a vector of the scene (Context::point, tangent, cotangent) reads and
 *   writes that vector;
 * - a variable created with Context::newPoint / newTangent owns a vector, allocated (to zero)
 *   on first use and kept until the Program is destroyed;
 * - every other node owns a temporary vector, allocated only on the states it lives on.
 *
 * Fusion: the component methods (addForce, addDForce, applyJT, applyDJT, addMDx) add to their
 * output. A term used only by a Sum is not computed in its own vector: its component call adds
 * directly into the vector of the sum. Only the terms used by no other node in use (see
 * Graph::usage) are fused, so that fusion never calls a component more often.
 *
 * assign(variable, value) is the only way to change the state of the computation. When the
 * variable is bound to the scene, the value is also pushed forward to the mapped states, so that
 * components reading the scene (collision, visual, assembly) see consistent values. After the
 * assignment, @p value is known to be stored in @p variable: its later evaluations read the
 * variable instead of recomputing it, until a variable it depends on is assigned. This is how a
 * point written as a function of an unknown (x = x0 (+) h v) is evaluated in the scene.
 *
 * Caching: a node is evaluated at most once between two assignments. Applying a LinOp
 * re-evaluates only the nodes depending on its seed: the linearization tasks (Map, Gradient,
 * PreparePullbackDerivative) are reused across applications.
 *
 * Hidden component state: a component caches data during its linearization call (Map,
 * Gradient, PreparePullbackDerivative). The Program tracks, for each component, which
 * linearization node it currently holds, and re-executes the right one before a dependent
 * derivative call if another one ran in between.
 *
 * The lowering is the only place aware of the sign conventions of SOFA: BaseForceField computes
 * the opposite of the generalized gradient (addForce: -g) and of its derivative (addDForce).
 *
 * Not in this sketch (hooks are marked TODO in the implementation):
 * - parallel execution of independent tasks with a TaskScheduler
 * - other fusions (absorb Scale(-1) into addForce, Scale into the factors of the calls)
 * - reuse of the vectors of dead nodes
 */
class SOFA_SIMULATION_CORE_API Program
{
public:
    explicit Program(const Context& context);
    ~Program();

    Program(const Program&) = delete;
    Program& operator=(const Program&) = delete;

    /// Parameters passed to the components (e.g. dt, implicit flag). Factors are set per task.
    core::MechanicalParams& mechanicalParams() { return m_mparams; }

    /// variable <- value. The variable must have been created by the Context.
    void assign(const Field& variable, const Field& value);

    SReal evaluate(const Scalar& s);

    /// Squared norm of a tangent or cotangent field, in the coordinates of the states.
    SReal squaredNorm(const Field& f);

    /**
     * @brief Human-readable execution plan: the steps of a first evaluation, in order.
     *
     * Each step computes one vector (named as in formula()) and lists its atomic operations:
     * calls of component methods (addForce, applyJT, ...) with their factors, and vector
     * operations (resetVec, vOp). For an operator, the steps marked with '*' depend on the seed:
     * they are the only ones executed again when the operator is applied again.
     */
    static std::string executionPlan(const Scalar& s, const std::string& name = "E");
    static std::string executionPlan(const Field& f, const std::string& name = "f");
    static std::string executionPlan(const LinOp& op, const std::string& name = "A");

    /// Task list of the evaluation of @p roots, with the component method each task calls
    /// (compact, for debugging the library: see executionPlan for a readable version).
    static std::string describe(const sofa::type::vector<NodePtr>& roots);
    static std::string describe(const LinOp& op);

    /// Number of tasks executed since construction (instrumentation, e.g. to check caching).
    [[nodiscard]] std::size_t nbExecutedTasks() const { return m_nbExecutedTasks; }

    /// Low-level access, for tests and for solvers outside the library: out = op(in).
    void apply(const LinOp& op, core::MultiVecDerivId in, core::MultiVecDerivId out);

private:
    friend class LinearSystem;

    struct Slot
    {
        core::MultiVecCoordId pointW;          ///< writable point vector (owned or bound)
        core::MultiVecDerivId derivW;          ///< writable tangent/cotangent vector (owned or bound)
        core::ConstMultiVecCoordId point;      ///< where to read the value (Point space)
        core::ConstMultiVecDerivId deriv;      ///< where to read the value (Tangent, Cotangent)
        SReal scalar { 0 };
        bool allocated { false };              ///< pointW/derivW owned by the Program
        bool bound { false };                  ///< the value is stored in a vector of the scene
        bool evaluated { false };              ///< the value is up to date
        bool linearized { false };             ///< the component holds the linearization of this node
    };

    void run(const NodePtr& root);
    /// Compute the value of @p node (or, with @p forLinearization, only call its component).
    void execute(const Node& node, bool forLinearization = false);

    /// out += value of @p node, for the ops whose component method adds to its output
    /// (for a Gradient, out += force = -gradient).
    void accumulate(const Node& node, core::MultiVecDerivId out);

    /// Is @p node computed by the Sum using it, directly in the vector of the sum?
    bool isFused(const Node& node);

    /// Execute a fused term: its component call adds into @p out, the vector of its sum.
    void executeFused(const Node& node, core::MultiVecDerivId out);

    void updateUsage();
    void ensureLinearized(const Node* linearization);
    Slot& slot(const Node* node) { return m_slots[node]; }
    void allocate(const Node& node, Slot& s);
    const Context::Binding* bindingOf(const Node& variable) const;

    /// Evaluate every node of @p op which does not depend on its seed.
    void linearize(const LinOp& op);

    /// A writable vector holding the value of @p f (copied in an owned vector if needed).
    core::MultiVecDerivId materialize(const Field& f);

    /// Write @p source (read ids on the states of @p variable) into the variable.
    void store(const Node& variable, const Slot& source);

    /// Bookkeeping after the storage of @p variable changed outside of a task.
    void written(const Node& variable);

    const Context& m_context;
    core::MechanicalParams m_mparams;
    common::VectorOperations m_vop;

    std::unordered_map<const Node*, Slot> m_slots;
    std::unordered_map<const Node*, Graph::Usage> m_usage; ///< consumers of the nodes in use
    std::map<const Node*, Context::Binding> m_overrides; ///< bindings of the seeds in apply()

    /// value -> variable holding it (set by assign)
    std::map<const Node*, const Node*> m_storedIn;

    /// linearization currently held by a component, per kind of linearization
    std::map<std::pair<const void*, Op>, const Node*> m_componentLinearization;

    std::size_t m_nbExecutedTasks { 0 };
};

}  // namespace sofa::simulation::expression
