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

#include <sofa/simulation/expression/Statement.h>

/**
 * @file Plan.h
 * @brief Statements compiled into a Plan: the list of tasks to run, and the vectors they use.
 *
 * A task is one call of a SOFA component method, or one operation on vectors. The compiler
 * (Compiler.h) writes the plan; the Program runs it, task after task.
 */
namespace sofa::simulation::expression
{

/**
 * @brief One call of a component method, or one operation on vectors.
 *
 * The output and the inputs are indices in Plan::vectors, or in the scalars of the plan for the
 * tasks computing a scalar. An input equal to -1 is absent (a zero vector).
 *
 * | action                  | computes                                        | SOFA method                         |
 * |-------------------------|-------------------------------------------------|-------------------------------------|
 * | SetToZero               | output = 0                                      | resetVec                            |
 * | CombineVectors          | output = inputs[0] + factor * inputs[1]         | vOp                                 |
 * | ProjectResponse         | output = P output                               | projectResponse of the constraints  |
 * | PropagateToMappedStates | output (a variable of the scene) is pushed to the mapped states | apply / applyJ of the mappings |
 * | Apply                   | output = phi(inputs[0])                         | BaseMapping::apply                  |
 * | ApplyJ                  | output = J inputs[0]                            | BaseMapping::applyJ                 |
 * | ApplyJT                 | output += J^T inputs[0]                         | BaseMapping::applyJT                |
 * | UpdateK                 | prepares the geometric stiffness for the force inputs[0] | BaseMapping::updateK       |
 * | ApplyDJT                | output += factor dJ^T[inputs[0]] inputs[1]      | BaseMapping::applyDJT               |
 * | AddForce                | output += force at the point inputs[0] and the rate inputs[1] | BaseForceField::addForce |
 * | AddDForce               | output += (factor K + secondFactor B) inputs[2], at inputs[0], inputs[1] | BaseForceField::addDForce |
 * | AddMDx                  | output += factor M inputs[0]                    | BaseMass::addMDx                    |
 * | GetPotentialEnergy      | scalar output = energy at the point inputs[0]   | BaseForceField::getPotentialEnergy  |
 * | SquaredNorm             | scalar output = |inputs[0]|^2                   | vDot                                |
 * | Dot                     | scalar output = <inputs[0], inputs[1]>          | vDot                                |
 * | SetScalar               | scalar output = factor                          |                                     |
 * | AddScalar               | scalar output += factor * scalar inputs[0]      |                                     |
 */
struct SOFA_SIMULATION_EXPRESSION_API Task
{
    enum class Action
    {
        SetToZero,
        CombineVectors,
        ProjectResponse,
        PropagateToMappedStates,
        Apply,
        ApplyJ,
        ApplyJT,
        UpdateK,
        ApplyDJT,
        AddForce,
        AddDForce,
        AddMDx,
        GetPotentialEnergy,
        SquaredNorm,
        Dot,
        SetScalar,
        AddScalar
    };

    Action action;

    /// The node this task computes: it gives the component called, and the names in the printouts.
    const Node* node { nullptr };

    int output { -1 };
    sofa::type::vector<int> inputs;
    SReal factor { 1 };
    SReal secondFactor { 0 };

    /// Does this task call a component (a mapping, a force field, a mass, the constraints)?
    [[nodiscard]] bool callsAComponent() const;

    /// Does this task compute a scalar (its output is a scalar, not a vector)?
    [[nodiscard]] bool computesAScalar() const;

    /// The vectors this task reads or writes (its output and inputs which are vectors).
    [[nodiscard]] sofa::type::vector<int> vectorsUsed() const;
};

/// A vector of a plan: one vector of each of its states.
struct SOFA_SIMULATION_EXPRESSION_API Vector
{
    enum class Storage
    {
        Variable,  ///< the vector of a variable: a vector of the scene, or a vector owned by the Program
        Temporary, ///< a vector of the Program, shared with the other plans when it is not in use
        Kept,      ///< a vector of the Program for this plan only: read after the plan, to apply an operator
        Imported,  ///< a Kept vector of another plan (the plan which linearized the operator)
        Join       ///< no storage: the vectors of other vectors, one per state (see pieces)
    };

    Storage storage { Storage::Temporary };
    bool isPoint { false };        ///< a vector of positions (VecCoord) or of derivatives (VecDeriv)
    StateList states;
    const Node* node { nullptr };  ///< the node whose value it holds (for a variable: the variable)

    sofa::type::vector<int> pieces; ///< Join: the vector of each state
    sofa::type::vector<int> slots;  ///< Temporary: on each state, which vector of the Program is used

    std::string name;               ///< for the printouts
    std::string definition;         ///< for the printouts
};

/**
 * @brief The hidden data of a component: what a call prepares for the next calls.
 *
 * - A mapping called with apply at a point keeps its Jacobian: preparedFor is the Map node.
 * - A force field called with addForce at a point keeps its stiffness: preparedFor is the Gradient node.
 * - A mapping called with updateK keeps its geometric stiffness: preparedFor is the cotangent node.
 */
struct SOFA_SIMULATION_EXPRESSION_API ComponentState
{
    const void* component { nullptr };
    bool isGeometricStiffness { false };
    const Node* preparedFor { nullptr };      ///< nullptr: changed by the plan, but not usable afterwards
    sofa::type::vector<const Node*> variables; ///< the variables preparedFor depends on
};

/// A value computed by a plan and read by another one (the linearization of an operator, read by
/// the plans applying it).
struct SOFA_SIMULATION_EXPRESSION_API KeptValue
{
    const Node* node { nullptr };
    int vector { -1 };
    sofa::type::vector<const Node*> variables; ///< the variables the value depends on
};

/**
 * @brief Compiled statements: the tasks, and the vectors they use.
 *
 * Built by compile() (Compiler.h), run by a Program. To print it, see inspection/PlanText.h.
 */
struct SOFA_SIMULATION_EXPRESSION_API Plan
{
    Statements statements;
    sofa::type::vector<std::string> descriptions; ///< of the statements, for the printouts

    sofa::type::vector<Task> tasks;
    sofa::type::vector<Vector> vectors;
    sofa::type::vector<std::string> scalarNames;  ///< one per scalar of the plan

    /// For each task, the tasks which must be finished before it starts (only the direct ones).
    /// Tasks which do not depend on each other could run in parallel (see Dependencies.h).
    sofa::type::vector<sofa::type::vector<int>> dependencies;

    /// The scalar computed for each Evaluate statement.
    sofa::type::vector<std::pair<const Node*, int>> evaluatedScalars;

    /// The values kept for the plans applying an operator (Linearize statements).
    sofa::type::vector<KeptValue> keptValues;

    /// The values this plan reads from the linearization of an operator (Imported vectors).
    sofa::type::vector<KeptValue> importedValues;

    /// The component states this plan uses, but does not prepare: a previous plan must have
    /// prepared them (the linearization of an operator).
    sofa::type::vector<ComponentState> requiredComponentStates;

    /// The component states at the end of the plan, for the components it called.
    sofa::type::vector<ComponentState> componentStatesAtEnd;
};

}  // namespace sofa::simulation::expression
