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
#include <sofa/simulation/expression/impl/Compiler.h>
#include <sofa/simulation/expression/impl/Plan.h>
#include <sofa/core/MechanicalParams.h>

#include <map>
#include <memory>
#include <optional>
#include <unordered_map>

namespace sofa::simulation::expression
{

class LinearSystem;

/**
 * @brief Runs statements on the vectors of the scene.
 *
 * Statements are compiled into a Plan the first time they are run (see impl/Compiler.h). The plan
 * and its vectors are kept: running the same statements again, e.g. at the next time step,
 * compiles and allocates nothing. Within one run, each value is computed once; between runs,
 * nothing is cached, except the linearization of operators (see linearize()).
 *
 * Vectors:
 * - a variable of the scene (Context::point, tangent, cotangent) is a vector of the scene;
 * - a variable owned by the program (Context::newPoint...) gets its own vector, zero at first;
 * - the temporary vectors are shared by all the plans of the program: on each state, a plan
 *   uses the first ones, and only during the life of each value.
 */
class SOFA_SIMULATION_EXPRESSION_API Program
{
public:
    explicit Program(const Context& context);
    ~Program(); ///< frees the vectors

    Program(const Program&) = delete;
    Program& operator=(const Program&) = delete;

    /// Parameters passed to the components (e.g. dt). The factors are set per call.
    core::MechanicalParams& mechanicalParams() { return m_mparams; }

    /// Runs the statements, in order.
    void run(const Statements& statements);

    void assign(const Field& variable, const Field& value); ///< run({assign(variable, value)})
    SReal evaluate(const Scalar& s);                         ///< run({evaluate(s)}), and its value
    SReal squaredNorm(const Field& u);                       ///< evaluate(squaredNorm(u))

    /// Value of @p s computed by the last run evaluating it.
    [[nodiscard]] SReal value(const Scalar& s) const;

    /// Runs linearize(op), unless the components and the vectors still hold this linearization:
    /// a run linearized @p op, and no variable it depends on was assigned since.
    void linearize(const LinOp& op);

    /// out = op(in). Linearizes @p op first if needed.
    void apply(const LinOp& op, core::MultiVecDerivId in, core::MultiVecDerivId out);

    /// The plan of the statements, e.g. to print it.
    const Plan& plan(const Statements& statements);

    /// The vector of a tangent or cotangent variable.
    core::MultiVecDerivId vectorOf(const Field& variable);

    /// Number of calls of component methods since the construction.
    [[nodiscard]] std::size_t nbComponentCalls() const { return m_nbComponentCalls; }

private:
    friend class LinearSystem;

    /// A plan, with its vectors.
    struct Compiled
    {
        Plan plan;
        bool allocated { false };
        std::map<int, sofa::type::vector<core::VecId>> kept; ///< ids of the Kept vectors, per state
        sofa::type::vector<core::MultiVecCoordId> coords;    ///< ids of the vectors, at this run
        sofa::type::vector<core::MultiVecDerivId> derivs;
        sofa::type::vector<SReal> scalars;
    };

    /// The plan applying an operator: out <- op(seed)
    struct Application
    {
        NodePtr out;
        std::unique_ptr<Compiled> compiled;
    };

    Compiled& compiled(const Statements& statements);
    Application& application(const LinOp& op);
    void run(Compiled& c);
    void execute(const Instruction& i, Compiled& c);

    void allocate(Compiled& c);
    void resolve(Compiled& c);
    core::VecId newVector(core::behavior::BaseMechanicalState* state, bool point);

    /// A variable has a new value. If it is a vector of the scene, it is pushed to the mapped states.
    void written(const Node& variable);

    /// Are the vectors and the components holding what the plan imports from a linearization?
    bool isReady(const Plan& plan);
    bool isUpToDate(const Node* n, std::size_t tick);

    struct Binding
    {
        core::MultiVecCoordId point;
        core::MultiVecDerivId deriv;
        bool scene { false }; ///< a vector of the scene: its new values are pushed to the mapped states
    };
    std::optional<Binding> bindingOf(const Node& variable) const; ///< of a variable not owned by the program
    CompileOptions compileOptions() const; ///< the bindings of the variables, for the compiler
    std::pair<core::MultiVecCoordId, core::MultiVecDerivId> ownedVector(const Node& variable);

    const Context& m_context;
    core::MechanicalParams m_mparams;

    std::map<sofa::type::vector<std::tuple<int, const Node*, const Node*>>, std::unique_ptr<Compiled>> m_plans;
    std::map<std::pair<const Node*, const Node*>, Application> m_applications;

    std::map<const Node*, Binding> m_bindings; ///< bindings of the seeds and outputs of apply()
    std::map<const Node*, std::pair<core::MultiVecCoordId, core::MultiVecDerivId>> m_owned;
    std::map<std::pair<core::behavior::BaseMechanicalState*, bool>, sofa::type::vector<core::VecId>> m_pool;
    sofa::type::vector<std::pair<core::behavior::BaseMechanicalState*, core::VecId>> m_allocated;

    std::map<const Node*, SReal> m_values; ///< of the evaluated scalars

    // What the linearizations hold. A tick counts the writes of the variables.
    struct Held
    {
        const Node* node;
        std::size_t tick;
    };
    struct Exported
    {
        core::MultiVecCoordId coord;
        core::MultiVecDerivId deriv;
        std::size_t tick;
    };
    std::size_t m_tick { 0 };
    std::unordered_map<const Node*, std::size_t> m_writtenAt;   ///< tick of the last write of each variable
    std::map<std::pair<const void*, char>, Held> m_held;         ///< linearization held by each component
    std::map<const Node*, Exported> m_exported;                  ///< vectors kept by the linearizations
    std::unordered_map<const Node*, sofa::type::vector<const Node*>> m_variablesOf;

    std::size_t m_nbComponentCalls { 0 };
};

}  // namespace sofa::simulation::expression
