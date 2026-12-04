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

LinearSystem::LinearSystem(Program& program, LinOp op, core::behavior::LinearSolver* solver)
    : m_program(program), m_op(std::move(op)), m_solver(solver)
{
    if (!m_solver || !m_solver->getLinearSystem())
    {
        throw std::logic_error("expression: a LinearSolver with a linear system is required");
    }
    if (m_op.isZero())
    {
        return;
    }

    match(m_op.output(), 1);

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
    switch (n.op)
    {
        case Op::Zero:
            return;

        // structure on the output side
        case Op::Sum:
        case Op::Join:
            for (const auto& term : n.inputs) match(term, coefficient);
            return;
        case Op::Scale:
            match(n.inputs[0], coefficient * n.factor);
            return;
        case Op::Project: // applied by the linear system itself
            match(n.inputs[0], coefficient);
            return;
        case Op::Pullback: // J^T (.) J: the linear system assembles through the mappings
            match(n.inputs[1], coefficient);
            return;

        // products of the components, SOFA signs: K = -dg/dx, B = -dg/dr
        case Op::MetricProduct:
            m_contributions[{'M', componentOf(n)}] += coefficient * inputCoefficient(n.inputs[1]);
            m_point = m_point ? m_point : rootOf(n.inputs[0].get());
            return;
        case Op::GradientDerivative:
        {
            const SReal c = coefficient * inputCoefficient(n.inputs[2]);
            m_contributions[{'K', componentOf(n)}] += -c * n.factor;
            m_contributions[{'B', componentOf(n)}] += -c * n.factor2;
            m_point = m_point ? m_point : rootOf(n.inputs[0].get());
            m_rate = m_rate ? m_rate : rootOf(n.inputs[1].get());
            return;
        }
        case Op::PullbackDerivative: // geometric stiffness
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
    if (t == m_op.seed()) return 1;
    switch (n.op)
    {
        case Op::Scale: return n.factor * inputCoefficient(n.inputs[0]);
        case Op::Project: return inputCoefficient(n.inputs[0]);
        case Op::Pushforward: return inputCoefficient(n.inputs[1]);
        case Op::Join:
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
    switch (n->op)
    {
        case Op::Map: return rootOf(n->inputs[0].get());
        case Op::Pushforward: return rootOf(n->inputs[1].get());
        case Op::Join:
            for (const auto& piece : n->inputs)
            {
                if (piece->op != Op::Map && piece->op != Op::Pushforward) return piece.get();
            }
            return rootOf(n->inputs.front().get());
        default: return n;
    }
}

void LinearSystem::assemble()
{
    if (m_op.isZero()) return;

    // evaluate the linearization (forces, maps, geometric stiffness) at the current state
    m_program.linearize(m_op);

    core::MechanicalParams mp(m_program.m_mparams);
    if (m_point)
    {
        const auto& s = m_program.slot(m_point);
        if (!s.bound)
        {
            throw std::logic_error("expression: the operator is linearized at a point which is not stored in the "
                                   "scene: assign it to a variable bound to the scene first");
        }
        mp.setX(s.point);
    }
    if (m_rate && m_program.slot(m_rate).bound)
    {
        mp.setV(m_program.slot(m_rate).deriv);
    }

    // the mappings read the cotangent of their geometric stiffness in the force vector of
    // their child state (f = -c)
    const core::MultiVecDerivId force = core::vec_id::write_access::force;
    for (const Node* c : m_mappingCotangents)
    {
        const auto& s = m_program.slot(c);
        for (auto* state : c->states)
        {
            state->vOp(&mp, force.getId(state), core::ConstVecId::null(), s.deriv.getId(state), -1.0);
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
    const Node& var = *solution.node();
    if (var.op != Op::Variable || var.space != Space::Tangent)
    {
        throw std::logic_error("expression: the solution of a linear system must be a tangent variable");
    }

    const auto b = m_program.materialize(rhs);
    m_program.run(solution.node());
    const auto u = m_program.slot(&var).derivW;

    auto* system = m_solver->getLinearSystem();
    system->setSystemSolution(u);
    system->setRHS(b);
    m_solver->solveSystem();
    system->dispatchSystemSolution(u);

    m_program.store(var, m_program.slot(&var)); // propagates to the mapped states if bound
    m_program.written(var);
}

}  // namespace sofa::simulation::expression
