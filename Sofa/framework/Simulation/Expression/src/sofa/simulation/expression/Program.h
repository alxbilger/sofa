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
#include <sofa/simulation/expression/impl/VectorStore.h>
#include <sofa/core/MechanicalParams.h>

#include <map>
#include <memory>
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
 * Vectors (see impl/VectorStore.h):
 * - a variable of the scene (Context::point, tangent, cotangent) is a vector of the scene;
 * - a variable owned by the program (Context::newPoint...) gets its own vector, zero at first;
 * - the temporary vectors are shared by all the plans of the program.
 *
 * Versions: each variable has a version, increased each time it is assigned. A linearization
 * records the versions of the variables it was computed with: it is still valid while they did
 * not change.
 */
class SOFA_SIMULATION_EXPRESSION_API Program
{
public:
    explicit Program(const Context& context);
    ~Program();

    Program(const Program&) = delete;
    Program& operator=(const Program&) = delete;

    /// Runs the statements, in order.
    void run(const Statements& statements);

    void assign(const Field& variable, const Field& value); ///< run({assign(variable, value)})
    SReal evaluate(const Scalar& scalar);                    ///< run({evaluate(scalar)}), and its value
    SReal squaredNorm(const Field& field);                   ///< evaluate(squaredNorm(field))

    /// The value of the scalar, computed by the last run evaluating it.
    [[nodiscard]] SReal value(const Scalar& scalar) const;

    /// Runs linearize(linearOperator), unless the components and the vectors still hold this
    /// linearization: a run linearized it, and no variable it depends on was assigned since.
    void linearize(const LinearOperator& linearOperator);

    /// output = linearOperator(input). Linearizes the operator first if needed.
    void apply(const LinearOperator& linearOperator, core::MultiVecDerivId input, core::MultiVecDerivId output);

    /// The vector of a tangent or cotangent variable.
    core::MultiVecDerivId vectorOf(const Field& variable);

    /// Tells the program that the vector of the variable was written outside of it (e.g. by a
    /// linear solver). If it is a vector of the scene, it is pushed to the mapped states.
    void variableWasWritten(const Field& variable);

    /// Parameters passed to the components (e.g. dt). The factors are set for each call.
    core::MechanicalParams& mechanicalParams() { return m_mechanicalParams; }

    /// The plan of the statements, e.g. to print it.
    const Plan& plan(const Statements& statements);

    /// The number of calls of component methods since the construction.
    [[nodiscard]] std::size_t numberOfComponentCalls() const { return m_numberOfComponentCalls; }

private:
    friend class LinearSystem;

    /// A plan, and the vectors it uses.
    struct PlanWithVectors
    {
        Plan plan;
        bool hasItsVectors { false };
        std::map<int, sofa::type::vector<core::VecId>> keptVectors; ///< of each Kept vector, on each of its states
        sofa::type::vector<core::MultiVecCoordId> positionVectors;  ///< of each vector of the plan, at this run
        sofa::type::vector<core::MultiVecDerivId> derivativeVectors;
        sofa::type::vector<SReal> scalars;

        /// Is the vector (an index in plan.vectors, -1 for none) defined on the state?
        [[nodiscard]] bool isOnState(int vector, core::behavior::BaseMechanicalState* state) const;

        /// The vector on one state; null if the vector is not on this state.
        [[nodiscard]] core::VecId vectorOnState(int vector, core::behavior::BaseMechanicalState* state) const;
    };

    /// The plan applying an operator: output <- operator(seed)
    struct Application
    {
        NodePtr output;
        std::unique_ptr<PlanWithVectors> planWithVectors;
    };

    /// What a linearization left in a component (see ComponentState), and the versions of the
    /// variables it was computed with.
    struct RecordedComponentState
    {
        const Node* preparedFor { nullptr };
        sofa::type::vector<std::size_t> versions;
    };

    /// A value kept by a linearization, and the versions of the variables it was computed with.
    struct RecordedKeptValue
    {
        core::MultiVecCoordId positions;
        core::MultiVecDerivId derivatives;
        sofa::type::vector<std::size_t> versions;
    };

    PlanWithVectors& planWithVectors(const Statements& statements);
    Application& application(const LinearOperator& linearOperator);
    CompileOptions compileOptions() const;

    void run(PlanWithVectors& planWithVectors);
    void findTheVectors(PlanWithVectors& planWithVectors);
    void execute(const Task& task, PlanWithVectors& planWithVectors);
    void recordTheResults(const PlanWithVectors& planWithVectors);

    void newVersionOf(const Node& variable);
    sofa::type::vector<std::size_t> versionsOf(const sofa::type::vector<const Node*>& variables) const;
    bool holdsTheLinearizationFor(const Plan& application) const;

    const Context& m_context;
    core::MechanicalParams m_mechanicalParams;
    VectorStore m_vectors;

    std::map<sofa::type::vector<std::tuple<int, const Node*, const Node*>>, std::unique_ptr<PlanWithVectors>> m_plans;
    std::map<std::pair<const Node*, const Node*>, Application> m_applications;

    std::unordered_map<const Node*, SReal> m_evaluatedScalars;

    std::unordered_map<const Node*, std::size_t> m_versionOf; ///< of each variable assigned at least once
    std::map<std::pair<const void*, bool>, RecordedComponentState> m_componentStates; ///< (component, geometric stiffness)
    std::unordered_map<const Node*, RecordedKeptValue> m_keptValues;

    std::size_t m_numberOfComponentCalls { 0 };
};

}  // namespace sofa::simulation::expression
