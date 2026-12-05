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

std::logic_error notLowerable(const Node& term, const std::string& reason)
{
    return std::logic_error("expression: the operator cannot be lowered to a LinearSolver (" + reason
                            + "): " + term.label());
}

const void* componentOf(const Node& n)
{
    return n.mapping ? static_cast<const void*>(n.mapping)
         : n.scalarFunction ? static_cast<const void*>(n.scalarFunction)
                            : static_cast<const void*>(n.metric);
}

}  // namespace

LinearSystem::LinearSystem(Program& program, LinearOperator linearOperator, core::behavior::LinearSolver* solver)
    : m_program(program), m_operator(std::move(linearOperator)), m_solver(solver)
{
    if (!m_solver || !m_solver->getLinearSystem())
    {
        throw std::logic_error("expression: a LinearSolver with a linear system is required");
    }
    if (m_operator.isZero())
    {
        return;
    }

    match(m_operator.output(), 1);

    // One factor per kind of product, shared by all the components
    auto factorOf = [this](char kind, SReal& factor)
    {
        bool known = false;
        for (const auto& [key, value] : m_contributions)
        {
            if (key.first != kind) continue;
            if (!known)
            {
                factor = value;
                known = true;
            }
            else if (std::abs(value - factor) > 1e-12 * std::max<SReal>(1, std::abs(factor)))
            {
                throw std::logic_error(std::string("expression: the operator cannot be lowered to a LinearSolver: "
                    "the components have different factors for the products of kind ") + kind);
            }
        }
    };
    factorOf('M', m_factors.m);
    factorOf('B', m_factors.b);
    factorOf('K', m_factors.k);
    // TODO: check that every component of the mapping graph contributes (a component missing in
    // the expression is still assembled by the LinearSolver)
}

void LinearSystem::match(const NodePtr& node, SReal coefficient)
{
    const Node& n = *node;
    switch (n.operation)
    {
        case Operation::Zero:
            return;

        // structure on the output side
        case Operation::Sum:
        case Operation::Join:
            for (const auto& term : n.inputs) match(term, coefficient);
            return;
        case Operation::Scale:
            match(n.inputs[0], coefficient * n.factor);
            return;
        case Operation::Project: // applied by the linear system itself
            match(n.inputs[0], coefficient);
            return;
        case Operation::Pullback: // J^T (.) J: the linear system assembles through the mappings
            match(n.inputs[1], coefficient);
            return;

        // products of the components, SOFA signs: K = -dg/dx, B = -dg/dr
        case Operation::MetricProduct:
            m_contributions[{'M', componentOf(n)}] += coefficient * inputCoefficient(n.inputs[1]);
            m_point = m_point ? m_point : rootOf(n.inputs[0].get());
            return;
        case Operation::GradientDerivative:
        {
            const SReal c = coefficient * inputCoefficient(n.inputs[2]);
            m_contributions[{'K', componentOf(n)}] += -c * n.factor;
            m_contributions[{'B', componentOf(n)}] += -c * n.secondFactor;
            m_point = m_point ? m_point : rootOf(n.inputs[0].get());
            m_rate = m_rate ? m_rate : rootOf(n.inputs[1].get());
            return;
        }
        case Operation::PullbackDerivative: // geometric stiffness
            m_contributions[{'K', componentOf(n)}] += -coefficient * inputCoefficient(n.inputs[2]);
            m_point = m_point ? m_point : rootOf(n.inputs[0].get());
            if (std::find(m_mappingCotangents.begin(), m_mappingCotangents.end(), n.inputs[1].get()) == m_mappingCotangents.end())
            {
                m_mappingCotangents.push_back(n.inputs[1].get());
            }
            return;

        default:
            throw notLowerable(n, "unexpected term");
    }
}

SReal LinearSystem::inputCoefficient(const NodePtr& t) const
{
    const Node& n = *t;
    if (t == m_operator.seed()) return 1;
    switch (n.operation)
    {
        case Operation::Scale: return n.factor * inputCoefficient(n.inputs[0]);
        case Operation::Project: return inputCoefficient(n.inputs[0]);
        case Operation::Pushforward: return inputCoefficient(n.inputs[1]);
        case Operation::Join:
        {
            const SReal c = inputCoefficient(n.inputs.front());
            for (const auto& piece : n.inputs)
            {
                if (std::abs(inputCoefficient(piece) - c) > 1e-12 * std::max<SReal>(1, std::abs(c)))
                    throw notLowerable(n, "non-uniform input");
            }
            return c;
        }
        default:
            throw notLowerable(n, "unexpected input");
    }
}

const Node* LinearSystem::rootOf(const Node* n)
{
    // walk back the maps (points) and the pushforwards (rates) to the root states
    switch (n->operation)
    {
        case Operation::Map: return rootOf(n->inputs[0].get());
        case Operation::Pushforward: return rootOf(n->inputs[1].get());
        case Operation::Join:
            for (const auto& piece : n->inputs)
            {
                if (piece->operation != Operation::Map && piece->operation != Operation::Pushforward) return piece.get();
            }
            return rootOf(n->inputs.front().get());
        default: return n;
    }
}

void LinearSystem::assemble()
{
    if (m_operator.isZero()) return;

    // the components hold the linearization: forces, mappings, geometric stiffness
    m_program.linearize(m_operator);

    core::MechanicalParams mp(m_program.mechanicalParams());
    if (m_point)
    {
        const auto point = m_program.m_vectors.bindingOf(*m_point);
        if (!point || !point->isInTheScene)
        {
            throw std::logic_error("expression: the operator is linearized at a point which is not a variable of the scene");
        }
        mp.setX(point->positions);
    }
    if (m_rate)
    {
        if (const auto rate = m_program.m_vectors.bindingOf(*m_rate); rate && rate->isInTheScene) mp.setV(rate->derivatives);
    }

    // the mappings read the cotangent of their geometric stiffness in the force vector of
    // their child state (f = -c)
    const core::MultiVecDerivId force = core::vec_id::write_access::force;
    for (const Node* c : m_mappingCotangents)
    {
        const auto& kept = m_program.m_keptValues.at(c);
        for (auto* state : c->states)
        {
            state->vOp(&mp, force.getId(state), core::ConstVecId::null(), kept.derivatives.getId(state), -1.0);
        }
    }

    mp.setMFactor(m_factors.m);
    mp.setBFactor(m_factors.b);
    mp.setKFactor(m_factors.k);
    mp.setSupportOnlySymmetricMatrix(!m_solver->supportNonSymmetricSystem());
    m_solver->getLinearSystem()->buildSystemMatrix(&mp);
}

void LinearSystem::solve(const Field& rhs, const Field& solution)
{
    if (solution.node()->operation != Operation::Variable || solution.space() != Space::Tangent)
    {
        throw std::logic_error("expression: the solution of a linear system must be a tangent variable");
    }
    const auto b = m_program.vectorOf(rhs);
    const auto u = m_program.vectorOf(solution);

    auto* system = m_solver->getLinearSystem();
    system->setSystemSolution(u);
    system->setRHS(b);
    m_solver->solveSystem();
    system->dispatchSystemSolution(u);

    m_program.variableWasWritten(solution);
}

}  // namespace sofa::simulation::expression
