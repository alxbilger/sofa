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
#include <sofa/simulation/expression/LinearSystem.h>

#include <sofa/core/behavior/BaseMatrixLinearSystem.h>
#include <sofa/core/behavior/BaseMechanicalState.h>
#include <sofa/core/behavior/LinearSolver.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sofa::simulation::expression
{

namespace
{

std::logic_error cannotBeLowered(const Node& term, const std::string& reason)
{
    return std::logic_error("expression: the operator cannot be lowered to a LinearSolver (" + reason + "): " + term.label());
}

const void* componentOf(const Node& node)
{
    if (node.mapping)
    {
        return node.mapping;
    }
    if (node.scalarFunction)
    {
        return node.scalarFunction;
    }
    return node.metric;
}

bool areEqual(SReal first, SReal second)
{
    return std::abs(first - second) <= 1e-12 * std::max<SReal>(1, std::abs(first));
}

void addTo(std::optional<SReal>& factor, SReal value)
{
    factor = factor.value_or(0) + value;
}

/// The factor shared by all the components having a product of this kind (0 if none has one).
SReal commonFactorOf(const type::vector<std::optional<SReal>>& factorOfEachComponent, const std::string& kind)
{
    std::optional<SReal> commonFactor;
    for (const auto& factor : factorOfEachComponent)
    {
        if (!factor)
        {
            continue;
        }
        if (!commonFactor)
        {
            commonFactor = factor;
        }
        else if (!areEqual(*factor, *commonFactor))
        {
            throw std::logic_error("expression: the operator cannot be lowered to a LinearSolver: "
                                   "the components have different factors for the " + kind + " products");
        }
    }
    return commonFactor.value_or(0);
}

}  // namespace


LinearSystem::LinearSystem(Program& program, LinearOperator linearOperator, core::behavior::LinearSolver* solver)
    : m_program(program)
    , m_operator(std::move(linearOperator))
    , m_solver(solver)
{
    if (!m_solver || !m_solver->getLinearSystem())
    {
        throw std::logic_error("expression: a LinearSolver with a linear system is required");
    }
    if (m_operator.isZero())
    {
        return;
    }

    recognizeTerm(m_operator.output(), 1);
    findTheCommonFactors();
}


/*****************************************************************************************
 * The structure of the operator: A = m M + b B + k K
 *****************************************************************************************/

/// Adds the factors of the term (multiplied by the coefficient) to the factors of its component.
void LinearSystem::recognizeTerm(const NodePtr& term, SReal coefficient)
{
    const Node& node = *term;

    switch (node.operation)
    {
        case Operation::Zero:
            return;

        // The structure on the output side
        case Operation::Sum:
        case Operation::Join:
            for (const auto& input : node.inputs)
            {
                recognizeTerm(input, coefficient);
            }
            return;

        case Operation::Scale:
            recognizeTerm(node.inputs[0], coefficient * node.factor);
            return;

        case Operation::Project:
            // applied by the linear system itself
            recognizeTerm(node.inputs[0], coefficient);
            return;

        case Operation::Pullback:
            // J^T (...) J: the linear system assembles through the mappings
            recognizeTerm(node.inputs[1], coefficient);
            return;

        // The products of the components, with the signs of SOFA: K = -dg/dx, B = -dg/dr
        case Operation::MetricProduct:
        {
            addTo(m_factorsOfEachComponent[componentOf(node)].mass, coefficient * coefficientOfTheSeedIn(node.inputs[1]));
            m_point = m_point ? m_point : rootVariableOf(node.inputs[0].get());
            return;
        }

        case Operation::GradientDerivative:
        {
            const SReal coefficientOfTheSeed = coefficient * coefficientOfTheSeedIn(node.inputs[2]);
            FactorsOfAComponent& factors = m_factorsOfEachComponent[componentOf(node)];
            addTo(factors.stiffness, -coefficientOfTheSeed * node.factor);
            addTo(factors.damping, -coefficientOfTheSeed * node.secondFactor);

            m_point = m_point ? m_point : rootVariableOf(node.inputs[0].get());
            m_rate = m_rate ? m_rate : rootVariableOf(node.inputs[1].get());
            return;
        }

        case Operation::PullbackDerivative:
        {
            // the geometric stiffness of a mapping, for a cotangent of its child states
            addTo(m_factorsOfEachComponent[componentOf(node)].stiffness, -coefficient * coefficientOfTheSeedIn(node.inputs[2]));
            m_point = m_point ? m_point : rootVariableOf(node.inputs[0].get());

            const Node* cotangent = node.inputs[1].get();
            auto& cotangents = m_cotangentsOfTheGeometricStiffness;
            if (std::find(cotangents.begin(), cotangents.end(), cotangent) == cotangents.end())
            {
                cotangents.push_back(cotangent);
            }
            return;
        }

        default:
            throw cannotBeLowered(node, "unexpected term");
    }
}

/// The tangent is the seed, multiplied by a coefficient and pushed through the mappings: the coefficient.
SReal LinearSystem::coefficientOfTheSeedIn(const NodePtr& tangent) const
{
    if (tangent == m_operator.seed())
    {
        return 1;
    }

    const Node& node = *tangent;
    switch (node.operation)
    {
        case Operation::Scale:
            return node.factor * coefficientOfTheSeedIn(node.inputs[0]);

        case Operation::Project:
            return coefficientOfTheSeedIn(node.inputs[0]);

        case Operation::Pushforward:
            return coefficientOfTheSeedIn(node.inputs[1]);

        case Operation::Join:
        {
            const SReal coefficient = coefficientOfTheSeedIn(node.inputs.front());
            for (const auto& piece : node.inputs)
            {
                if (!areEqual(coefficientOfTheSeedIn(piece), coefficient))
                {
                    throw cannotBeLowered(node, "non-uniform input");
                }
            }
            return coefficient;
        }

        default:
            throw cannotBeLowered(node, "unexpected input");
    }
}

/// The variable of the root states a point (or a rate) comes from, through the maps (or the pushforwards).
const Node* LinearSystem::rootVariableOf(const Node* pointOrRate)
{
    switch (pointOrRate->operation)
    {
        case Operation::Map:
            return rootVariableOf(pointOrRate->inputs[0].get());

        case Operation::Pushforward:
            return rootVariableOf(pointOrRate->inputs[1].get());

        case Operation::Join:
            for (const auto& piece : pointOrRate->inputs)
            {
                if (piece->operation != Operation::Map && piece->operation != Operation::Pushforward)
                {
                    return piece.get();
                }
            }
            return rootVariableOf(pointOrRate->inputs.front().get());

        default:
            return pointOrRate;
    }
}

/// One factor per kind of product, shared by all the components.
void LinearSystem::findTheCommonFactors()
{
    // TODO: check that every component of the mapping graph contributes (a component missing in
    // the expression is still assembled by the LinearSolver)
    type::vector<std::optional<SReal>> massFactors;
    type::vector<std::optional<SReal>> dampingFactors;
    type::vector<std::optional<SReal>> stiffnessFactors;
    for (const auto& [component, factors] : m_factorsOfEachComponent)
    {
        massFactors.push_back(factors.mass);
        dampingFactors.push_back(factors.damping);
        stiffnessFactors.push_back(factors.stiffness);
    }

    m_factors.mass = commonFactorOf(massFactors, "mass");
    m_factors.damping = commonFactorOf(dampingFactors, "damping");
    m_factors.stiffness = commonFactorOf(stiffnessFactors, "stiffness");
}


/*****************************************************************************************
 * Assembly and solution
 *****************************************************************************************/

void LinearSystem::assemble()
{
    if (m_operator.isZero())
    {
        return;
    }

    // the components hold the linearization: forces, mappings, geometric stiffness
    m_program.linearize(m_operator);

    // the components assemble at the point and the rate of the linearization
    core::MechanicalParams mechanicalParams(m_program.mechanicalParams());
    if (m_point)
    {
        const auto point = m_program.m_vectors.bindingOf(*m_point);
        if (!point || !point->isInTheScene)
        {
            throw std::logic_error("expression: the operator is linearized at a point which is not a variable of the scene");
        }
        mechanicalParams.setX(point->positions);
    }
    if (m_rate)
    {
        const auto rate = m_program.m_vectors.bindingOf(*m_rate);
        if (rate && rate->isInTheScene)
        {
            mechanicalParams.setV(rate->derivatives);
        }
    }

    // the mappings read the cotangent of their geometric stiffness in the force vector of their
    // child states (f = -c)
    const core::MultiVecDerivId force = core::vec_id::write_access::force;
    for (const Node* cotangent : m_cotangentsOfTheGeometricStiffness)
    {
        const auto& kept = m_program.m_keptValues.at(cotangent);
        for (auto* state : cotangent->states)
        {
            state->vOp(&mechanicalParams, force.getId(state), core::ConstVecId::null(), kept.derivatives.getId(state), -1.0);
        }
    }

    mechanicalParams.setMFactor(m_factors.mass);
    mechanicalParams.setBFactor(m_factors.damping);
    mechanicalParams.setKFactor(m_factors.stiffness);
    mechanicalParams.setSupportOnlySymmetricMatrix(!m_solver->supportNonSymmetricSystem());
    m_solver->getLinearSystem()->buildSystemMatrix(&mechanicalParams);
}

void LinearSystem::solve(const Field& rightHandSide, const Field& solution)
{
    if (solution.node()->operation != Operation::Variable || solution.space() != Space::Tangent)
    {
        throw std::logic_error("expression: the solution of a linear system must be a tangent variable");
    }

    const core::MultiVecDerivId rightHandSideVector = m_program.vectorOf(rightHandSide);
    const core::MultiVecDerivId solutionVector = m_program.vectorOf(solution);

    auto* system = m_solver->getLinearSystem();
    system->setSystemSolution(solutionVector);
    system->setRHS(rightHandSideVector);
    m_solver->solveSystem();
    system->dispatchSystemSolution(solutionVector);

    m_program.variableWasWritten(solution);
}

}  // namespace sofa::simulation::expression
