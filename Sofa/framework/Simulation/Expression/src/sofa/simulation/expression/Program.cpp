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
#include <sofa/simulation/expression/Program.h>
#include <sofa/simulation/expression/impl/Compiler.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>
#include <sofa/core/behavior/BaseMechanicalState.h>
#include <sofa/core/behavior/BaseProjectiveConstraintSet.h>
#include <sofa/simulation/DifferentialOperations.h>
#include <sofa/simulation/MappingGraph.h>

#include <algorithm>
#include <stdexcept>

namespace sofa::simulation::expression
{

using Action = Task::Action;

Program::Program(const Context& context)
    : m_context(context)
    , m_mechanicalParams(*core::ExecParams::defaultInstance())
    , m_vectors(context, m_mechanicalParams)
{
}

Program::~Program() = default;


/*****************************************************************************************
 * Statements
 *****************************************************************************************/

void Program::run(const Statements& statements)
{
    run(planWithVectors(statements));
}

void Program::assign(const Field& variable, const Field& value)
{
    run({ expression::assign(variable, value) });
}

SReal Program::evaluate(const Scalar& scalar)
{
    run({ expression::evaluate(scalar) });
    return value(scalar);
}

SReal Program::squaredNorm(const Field& field)
{
    return evaluate(expression::squaredNorm(field));
}

SReal Program::value(const Scalar& scalar) const
{
    if (scalar.node()->operation == Operation::Constant)
    {
        return scalar.node()->factor;
    }

    const auto evaluated = m_evaluatedScalars.find(scalar.node().get());
    if (evaluated == m_evaluatedScalars.end())
    {
        throw std::logic_error("expression: this scalar was not evaluated");
    }
    return evaluated->second;
}

const Plan& Program::plan(const Statements& statements)
{
    return planWithVectors(statements).plan;
}

/// The plan of the statements, compiled the first time.
Program::PlanWithVectors& Program::planWithVectors(const Statements& statements)
{
    sofa::type::vector<std::tuple<int, const Node*, const Node*>> key;
    for (const auto& statement : statements)
    {
        key.push_back({ static_cast<int>(statement.kind), statement.target.get(), statement.value.get() });
    }

    auto& compiled = m_plans[key];
    if (!compiled)
    {
        compiled = std::make_unique<PlanWithVectors>();
        compiled->plan = compile(statements, compileOptions());
    }
    return *compiled;
}

/// What the compiler needs to know about the vectors of the variables.
CompileOptions Program::compileOptions() const
{
    CompileOptions options;

    options.isSceneVariable = [this](const Node* variable)
    {
        const auto binding = m_vectors.bindingOf(*variable);
        return binding && binding->isInTheScene;
    };

    options.sceneVectorOf = [this](const Node* variable, const core::behavior::BaseMechanicalState* state)
    {
        const auto binding = m_vectors.bindingOf(*variable);
        if (!binding || !binding->isInTheScene)
        {
            return core::VecId::null();
        }
        if (variable->space == Space::Point)
        {
            return core::VecId(binding->positions.getId(state));
        }
        return core::VecId(binding->derivatives.getId(state));
    };

    return options;
}


/*****************************************************************************************
 * Operators
 *****************************************************************************************/

void Program::linearize(const LinearOperator& linearOperator)
{
    if (linearOperator.isZero() || holdsTheLinearizationFor(application(linearOperator).planWithVectors->plan))
    {
        return;
    }

    run({ expression::linearize(linearOperator) });

    if (!holdsTheLinearizationFor(application(linearOperator).planWithVectors->plan))
    {
        throw std::logic_error("expression: the linearization of the operator does not prepare its application");
    }
}

void Program::apply(const LinearOperator& linearOperator, core::MultiVecDerivId input, core::MultiVecDerivId output)
{
    if (linearOperator.isZero())
    {
        for (auto* state : m_context.rootStates())
        {
            state->resetVec(&m_mechanicalParams, output.getId(state));
        }
        return;
    }

    linearize(linearOperator);

    Application& applied = application(linearOperator);
    m_vectors.bind(*linearOperator.seed(), input);
    m_vectors.bind(*applied.output, output);
    run(*applied.planWithVectors);
}

/// The plan output <- operator(seed), the seed and the output being bound to the vectors given to apply().
Program::Application& Program::application(const LinearOperator& linearOperator)
{
    Application& applied = m_applications[{ linearOperator.seed().get(), linearOperator.output().get() }];

    if (!applied.planWithVectors)
    {
        const Node& result = *linearOperator.output();
        applied.output = m_context.graph()->freshVariable(result.space, result.states, "out");
        m_vectors.bind(*linearOperator.seed(), {});
        m_vectors.bind(*applied.output, {});

        CompileOptions options = compileOptions();
        options.appliedSeed = linearOperator.seed().get();

        applied.planWithVectors = std::make_unique<PlanWithVectors>();
        applied.planWithVectors->plan = compile({ { Statement::Kind::Assign, applied.output, linearOperator.output() } }, options);
    }
    return applied;
}

/// Do the components and the kept vectors hold what the application of an operator reads, computed
/// with the current versions of the variables?
bool Program::holdsTheLinearizationFor(const Plan& application) const
{
    for (const ComponentState& required : application.requiredComponentStates)
    {
        const auto recorded = m_componentStates.find({ required.component, required.isGeometricStiffness });
        if (recorded == m_componentStates.end()
            || recorded->second.preparedFor != required.preparedFor
            || recorded->second.versions != versionsOf(required.variables))
        {
            return false;
        }
    }

    for (const KeptValue& imported : application.importedValues)
    {
        const auto recorded = m_keptValues.find(imported.node);
        if (recorded == m_keptValues.end() || recorded->second.versions != versionsOf(imported.variables))
        {
            return false;
        }
    }

    return true;
}


/*****************************************************************************************
 * Versions of the variables
 *****************************************************************************************/

void Program::newVersionOf(const Node& variable)
{
    ++m_versionOf[&variable];
}

sofa::type::vector<std::size_t> Program::versionsOf(const sofa::type::vector<const Node*>& variables) const
{
    sofa::type::vector<std::size_t> versions;
    for (const Node* variable : variables)
    {
        const auto version = m_versionOf.find(variable);
        versions.push_back(version == m_versionOf.end() ? 0 : version->second);
    }
    return versions;
}

void Program::variableWasWritten(const Field& variable)
{
    const Node& node = *variable.node();
    newVersionOf(node);

    const auto binding = m_vectors.bindingOf(node);
    if (!binding || !binding->isInTheScene)
    {
        return;
    }

    core::MechanicalParams mechanicalParams(m_mechanicalParams);
    if (node.space == Space::Point)
    {
        common::DifferentialOperations::pushforwardCoord(m_context.mappingGraph(), mechanicalParams, binding->positions);
    }
    else if (node.space == Space::Tangent)
    {
        common::DifferentialOperations::pushforwardTangent(m_context.mappingGraph(), mechanicalParams, binding->derivatives);
    }
}


/*****************************************************************************************
 * Vectors
 *****************************************************************************************/

core::MultiVecDerivId Program::vectorOf(const Field& variable)
{
    const Node& node = *variable.node();
    if (node.operation != Operation::Variable || node.space == Space::Point)
    {
        throw std::invalid_argument("expression: vectorOf expects a tangent or cotangent variable");
    }
    return m_vectors.vectorsOf(node).derivatives;
}

/// The vectors of the Program used by each vector of the plan, at this run (the bindings of the
/// variables can change between two runs).
void Program::findTheVectors(PlanWithVectors& planWithVectors)
{
    const Plan& plan = planWithVectors.plan;

    // The kept vectors are allocated once, for this plan only
    if (!planWithVectors.hasItsVectors)
    {
        for (std::size_t index = 0; index < plan.vectors.size(); ++index)
        {
            const Vector& vector = plan.vectors[index];
            if (vector.storage == Vector::Storage::Kept)
            {
                for (auto* state : vector.states)
                {
                    planWithVectors.keptVectors[static_cast<int>(index)].push_back(m_vectors.newVector(state, vector.isPoint));
                }
            }
        }

        planWithVectors.positionVectors.resize(plan.vectors.size());
        planWithVectors.derivativeVectors.resize(plan.vectors.size());
        planWithVectors.scalars.resize(plan.scalarNames.size());
        planWithVectors.hasItsVectors = true;
    }

    for (std::size_t index = 0; index < plan.vectors.size(); ++index)
    {
        const Vector& vector = plan.vectors[index];
        auto& positions = planWithVectors.positionVectors[index];
        auto& derivatives = planWithVectors.derivativeVectors[index];

        const auto setOnState = [&](std::size_t stateIndex, core::VecId id)
        {
            if (vector.isPoint)
            {
                positions.setId(vector.states[stateIndex], core::VecCoordId(id));
            }
            else
            {
                derivatives.setId(vector.states[stateIndex], core::VecDerivId(id));
            }
        };

        switch (vector.storage)
        {
            case Vector::Storage::Variable:
            {
                const auto vectorsOfTheVariable = m_vectors.vectorsOf(*vector.node);
                positions = vectorsOfTheVariable.positions;
                derivatives = vectorsOfTheVariable.derivatives;
                break;
            }

            case Vector::Storage::Temporary:
            {
                for (std::size_t stateIndex = 0; stateIndex < vector.states.size(); ++stateIndex)
                {
                    if (vector.slots[stateIndex] >= 0)
                    {
                        setOnState(stateIndex, m_vectors.temporaryVector(vector.states[stateIndex], vector.isPoint, vector.slots[stateIndex]));
                    }
                }
                break;
            }

            case Vector::Storage::Kept:
            {
                for (std::size_t stateIndex = 0; stateIndex < vector.states.size(); ++stateIndex)
                {
                    setOnState(stateIndex, planWithVectors.keptVectors.at(static_cast<int>(index))[stateIndex]);
                }
                break;
            }

            case Vector::Storage::Imported:
            {
                const auto kept = m_keptValues.find(vector.node);
                if (kept == m_keptValues.end())
                {
                    throw std::logic_error("expression: the operator is not linearized");
                }
                positions = kept->second.positions;
                derivatives = kept->second.derivatives;
                break;
            }

            case Vector::Storage::Join:
            {
                // the pieces come before the join in the plan: their vectors are known
                for (std::size_t stateIndex = 0; stateIndex < vector.states.size(); ++stateIndex)
                {
                    const int piece = vector.pieces[stateIndex];
                    auto* state = vector.states[stateIndex];
                    if (vector.isPoint)
                    {
                        setOnState(stateIndex, planWithVectors.positionVectors[piece].getId(state));
                    }
                    else
                    {
                        setOnState(stateIndex, planWithVectors.derivativeVectors[piece].getId(state));
                    }
                }
                break;
            }
        }
    }
}


/*****************************************************************************************
 * Execution
 *****************************************************************************************/

void Program::run(PlanWithVectors& planWithVectors)
{
    findTheVectors(planWithVectors);

    for (const Task& task : planWithVectors.plan.tasks)
    {
        execute(task, planWithVectors);
    }

    recordTheResults(planWithVectors);
}

/// After a run: the new versions of the assigned variables, the evaluated scalars, and what the
/// linearizations left in the components and in the kept vectors.
void Program::recordTheResults(const PlanWithVectors& planWithVectors)
{
    const Plan& plan = planWithVectors.plan;

    for (const Statement& statement : plan.statements)
    {
        if (statement.kind == Statement::Kind::Assign)
        {
            newVersionOf(*statement.target);
        }
    }

    for (const auto& [scalar, index] : plan.evaluatedScalars)
    {
        m_evaluatedScalars[scalar] = planWithVectors.scalars[index];
    }

    for (const ComponentState& state : plan.componentStatesAtEnd)
    {
        m_componentStates[{ state.component, state.isGeometricStiffness }] = { state.preparedFor, versionsOf(state.variables) };
    }

    for (const KeptValue& kept : plan.keptValues)
    {
        m_keptValues[kept.node] = { planWithVectors.positionVectors[kept.vector],
                                    planWithVectors.derivativeVectors[kept.vector],
                                    versionsOf(kept.variables) };
    }
}

bool Program::PlanWithVectors::isOnState(int vector, core::behavior::BaseMechanicalState* state) const
{
    if (vector < 0)
    {
        return false;
    }
    const auto& states = plan.vectors[vector].states;
    return std::binary_search(states.begin(), states.end(), state);
}

core::VecId Program::PlanWithVectors::vectorOnState(int vector, core::behavior::BaseMechanicalState* state) const
{
    if (!isOnState(vector, state))
    {
        return core::VecId::null();
    }
    if (plan.vectors[vector].isPoint)
    {
        return positionVectors[vector].getId(state);
    }
    return derivativeVectors[vector].getId(state);
}

/// The only place calling the components.
void Program::execute(const Task& task, PlanWithVectors& planWithVectors)
{
    const auto& vectors = planWithVectors.plan.vectors;
    auto& scalars = planWithVectors.scalars;

    const auto& positions = planWithVectors.positionVectors;     // of each vector of the plan
    const auto& derivatives = planWithVectors.derivativeVectors; // of each vector of the plan
    const auto& inputs = task.inputs;
    const int output = task.output;

    core::MechanicalParams mechanicalParams(m_mechanicalParams);

    switch (task.action)
    {
        case Action::SetToZero:
        {
            for (auto* state : vectors[output].states)
            {
                state->resetVec(&mechanicalParams, planWithVectors.vectorOnState(output, state));
            }
            break;
        }

        case Action::CombineVectors:
        {
            // output = first + factor * second, on each state of the output
            const int first = inputs[0];
            const int second = inputs.size() > 1 ? inputs[1] : -1;
            for (auto* state : vectors[output].states)
            {
                const bool leavesTheOutputUnchanged = first == output && !planWithVectors.isOnState(second, state);
                if (!leavesTheOutputUnchanged)
                {
                    state->vOp(&mechanicalParams, planWithVectors.vectorOnState(output, state), planWithVectors.vectorOnState(first, state),
                               planWithVectors.vectorOnState(second, state), task.factor);
                }
            }
            break;
        }

        case Action::ProjectResponse:
        {
            // the constraints on the states of the vector
            mechanicalParams.setDx(derivatives[output]);
            m_context.mappingGraph().algorithms.traverse_([&](core::behavior::BaseProjectiveConstraintSet& constraint)
            {
                const auto& constrainedStates = constraint.getMechanicalStates();
                const bool isOnTheVector = std::all_of(constrainedStates.begin(), constrainedStates.end(),
                                                       [&](auto* state) { return planWithVectors.isOnState(output, state); });
                if (isOnTheVector)
                {
                    constraint.projectResponse(&mechanicalParams, derivatives[output]);
                }
            });
            break;
        }

        case Action::PropagateToMappedStates:
        {
            if (task.node->space == Space::Point)
            {
                common::DifferentialOperations::pushforwardCoord(m_context.mappingGraph(), mechanicalParams, positions[output]);
            }
            else
            {
                common::DifferentialOperations::pushforwardTangent(m_context.mappingGraph(), mechanicalParams, derivatives[output]);
            }
            break;
        }

        case Action::Apply:
        {
            task.node->mapping->apply(&mechanicalParams, positions[output], positions[inputs[0]]);
            break;
        }

        case Action::ApplyJ:
        {
            task.node->mapping->applyJ(&mechanicalParams, derivatives[output], derivatives[inputs[0]]);
            break;
        }

        case Action::ApplyJT:
        {
            task.node->mapping->applyJT(&mechanicalParams, derivatives[output], derivatives[inputs[0]]);
            break;
        }

        case Action::UpdateK:
        {
            task.node->mapping->updateK(&mechanicalParams, derivatives[inputs[0]]);
            break;
        }

        case Action::ApplyDJT:
        {
            const auto childForce = derivatives[inputs[0]];
            mechanicalParams.setDx(derivatives[inputs[1]]);
            mechanicalParams.setF(childForce); // some mappings read the child force in the parameters
            mechanicalParams.setKFactor(task.factor);
            task.node->mapping->applyDJT(&mechanicalParams, derivatives[output], childForce);
            break;
        }

        case Action::AddForce:
        {
            task.node->scalarFunction->addForce(&mechanicalParams, derivatives[output], positions[inputs[0]], derivatives[inputs[1]]);
            break;
        }

        case Action::AddDForce:
        {
            mechanicalParams.setKFactor(task.factor);
            mechanicalParams.setBFactor(task.secondFactor);
            task.node->scalarFunction->addDForce(&mechanicalParams, derivatives[output], derivatives[inputs[2]],
                                                 positions[inputs[0]], derivatives[inputs[1]]);
            break;
        }

        case Action::AddMDx:
        {
            mechanicalParams.setDx(derivatives[inputs[0]]);
            task.node->metric->addMDx(&mechanicalParams, derivatives[output], task.factor);
            break;
        }

        case Action::GetPotentialEnergy:
        {
            scalars[output] = task.node->scalarFunction->getPotentialEnergy(&mechanicalParams, positions[inputs[0]]);
            break;
        }

        case Action::SquaredNorm:
        {
            const int field = inputs[0];
            scalars[output] = 0;
            for (auto* state : vectors[field].states)
            {
                scalars[output] += state->vDot(&mechanicalParams, planWithVectors.vectorOnState(field, state), planWithVectors.vectorOnState(field, state));
            }
            break;
        }

        case Action::Dot:
        {
            // on the states of both fields (zero elsewhere)
            const int cotangent = inputs[0];
            const int tangent = inputs[1];
            scalars[output] = 0;
            for (auto* state : vectors[cotangent].states)
            {
                if (planWithVectors.isOnState(tangent, state))
                {
                    scalars[output] += state->vDot(&mechanicalParams, planWithVectors.vectorOnState(cotangent, state), planWithVectors.vectorOnState(tangent, state));
                }
            }
            break;
        }

        case Action::SetScalar:
        {
            scalars[output] = task.factor;
            break;
        }

        case Action::AddScalar:
        {
            scalars[output] += task.factor * scalars[inputs[0]];
            break;
        }
    }

    if (task.callsAComponent())
    {
        ++m_numberOfComponentCalls;
    }
}

}  // namespace sofa::simulation::expression
