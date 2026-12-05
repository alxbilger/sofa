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
#include <sofa/simulation/expression/Expression.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>
#include <sofa/core/behavior/BaseMechanicalState.h>

#include <algorithm>
#include <functional>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace sofa::simulation::expression
{

/*****************************************************************************************
 * Handles
 *****************************************************************************************/

namespace
{
const std::shared_ptr<Graph>& graphOf(const Expr& a, const Expr& b)
{
    if (a.graph() != b.graph()) throw std::invalid_argument("expression: expressions from different graphs");
    return a.graph();
}
}  // namespace

Scalar operator+(const Scalar& a, const Scalar& b)
{
    const auto& g = graphOf(a, b);
    return { g, g->sum({ a.node(), b.node() }) };
}

Scalar operator*(SReal a, const Scalar& s)
{
    return { s.graph(), s.graph()->scale(a, s.node()) };
}

Field operator+(const Field& a, const Field& b)
{
    const auto& g = graphOf(a, b);
    return { g, g->sum({ a.node(), b.node() }) };
}

Field operator-(const Field& a, const Field& b) { return a + (-1 * b); }
Field operator-(const Field& a) { return -1 * a; }

Field operator*(SReal a, const Field& f)
{
    return { f.graph(), f.graph()->scale(a, f.node()) };
}

Field retract(const Field& x, const Field& t)
{
    const auto& g = graphOf(x, t);
    return { g, g->retract(x.node(), t.node()) };
}

Scalar squaredNorm(const Field& u)
{
    return { u.graph(), u.graph()->squaredNorm(u.node()) };
}

Scalar dot(const Field& c, const Field& t)
{
    const auto& g = graphOf(c, t);
    return { g, g->dot(c.node(), t.node()) };
}

Field substitute(const Field& e, const Field& what, const Field& by)
{
    const auto& g = graphOf(e, by);
    return { g, g->substitute(e.node(), { { what.node().get(), by.node() } }) };
}

Scalar substitute(const Scalar& e, const Field& what, const Field& by)
{
    const auto& g = graphOf(e, by);
    return { g, g->substitute(e.node(), { { what.node().get(), by.node() } }) };
}

LinearOperator substitute(const LinearOperator& linearOperator, const Field& what, const Field& by)
{
    if (linearOperator.isZero()) return linearOperator;
    return { linearOperator.graph(), linearOperator.seed(), linearOperator.graph()->substitute(linearOperator.output(), { { what.node().get(), by.node() } }) };
}

Field LinearOperator::operator()(const Field& t) const
{
    if (isZero()) return { t.graph(), t.graph()->zero(Space::Cotangent, m_output ? m_output->states : t.node()->states) };
    return { m_graph, m_graph->substitute(m_output, { { m_seed.get(), t.node() } }) };
}

LinearOperator operator+(const LinearOperator& a, const LinearOperator& b)
{
    if (a.isZero()) return b;
    if (b.isZero()) return a;
    auto& g = *a.graph();
    // both operators are rewritten with a common seed
    const auto seed = g.freshVariable(Space::Tangent, unionOf(a.seed()->states, b.seed()->states), "seed");
    const auto oa = g.substitute(a.output(), { { a.seed().get(), seed } });
    const auto ob = g.substitute(b.output(), { { b.seed().get(), seed } });
    return { a.graph(), seed, g.sum({ oa, ob }) };
}

LinearOperator operator-(const LinearOperator& a, const LinearOperator& b) { return a + (-1 * b); }
LinearOperator operator-(const LinearOperator& a) { return -1 * a; }

LinearOperator operator*(SReal a, const LinearOperator& linearOperator)
{
    if (linearOperator.isZero()) return linearOperator;
    return { linearOperator.graph(), linearOperator.seed(), linearOperator.graph()->scale(a, linearOperator.output()) };
}

}  // namespace sofa::simulation::expression
