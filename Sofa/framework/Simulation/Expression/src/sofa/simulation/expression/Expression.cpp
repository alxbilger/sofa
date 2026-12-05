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

#include <stdexcept>

namespace sofa::simulation::expression
{

namespace
{

/// The graph of both expressions: they must have been built by the same Context.
const std::shared_ptr<Graph>& graphOf(const Expression& first, const Expression& second)
{
    if (first.graph() != second.graph())
    {
        throw std::invalid_argument("expression: expressions from different graphs");
    }
    return first.graph();
}

}  // namespace


/*****************************************************************************************
 * Scalars and fields
 *****************************************************************************************/

Scalar operator+(const Scalar& first, const Scalar& second)
{
    const auto& graph = graphOf(first, second);
    return { graph, graph->sum({ first.node(), second.node() }) };
}

Scalar operator*(SReal factor, const Scalar& scalar)
{
    return { scalar.graph(), scalar.graph()->scale(factor, scalar.node()) };
}

Field operator+(const Field& first, const Field& second)
{
    const auto& graph = graphOf(first, second);
    return { graph, graph->sum({ first.node(), second.node() }) };
}

Field operator-(const Field& first, const Field& second)
{
    return first + (-1 * second);
}

Field operator-(const Field& field)
{
    return -1 * field;
}

Field operator*(SReal factor, const Field& field)
{
    return { field.graph(), field.graph()->scale(factor, field.node()) };
}

Field retract(const Field& point, const Field& tangent)
{
    const auto& graph = graphOf(point, tangent);
    return { graph, graph->retract(point.node(), tangent.node()) };
}

Scalar squaredNorm(const Field& field)
{
    return { field.graph(), field.graph()->squaredNorm(field.node()) };
}

Scalar dot(const Field& cotangent, const Field& tangent)
{
    const auto& graph = graphOf(cotangent, tangent);
    return { graph, graph->dot(cotangent.node(), tangent.node()) };
}

Field substitute(const Field& expression, const Field& replaced, const Field& replacement)
{
    const auto& graph = graphOf(expression, replacement);
    return { graph, graph->substitute(expression.node(), { { replaced.node().get(), replacement.node() } }) };
}

Scalar substitute(const Scalar& expression, const Field& replaced, const Field& replacement)
{
    const auto& graph = graphOf(expression, replacement);
    return { graph, graph->substitute(expression.node(), { { replaced.node().get(), replacement.node() } }) };
}


/*****************************************************************************************
 * Linear operators
 *****************************************************************************************/

Field LinearOperator::operator()(const Field& tangent) const
{
    if (isZero())
    {
        const StateList& states = m_output ? m_output->states : tangent.node()->states;
        return { tangent.graph(), tangent.graph()->zero(Space::Cotangent, states) };
    }
    return { m_graph, m_graph->substitute(m_output, { { m_seed.get(), tangent.node() } }) };
}

LinearOperator operator+(const LinearOperator& first, const LinearOperator& second)
{
    if (first.isZero())
    {
        return second;
    }
    if (second.isZero())
    {
        return first;
    }

    // both operators are written with a common seed, then their outputs are added
    Graph& graph = *first.graph();
    const NodePtr seed = graph.freshVariable(Space::Tangent, unionOf(first.seed()->states, second.seed()->states), "seed");
    const NodePtr firstOutput = graph.substitute(first.output(), { { first.seed().get(), seed } });
    const NodePtr secondOutput = graph.substitute(second.output(), { { second.seed().get(), seed } });
    return { first.graph(), seed, graph.sum({ firstOutput, secondOutput }) };
}

LinearOperator operator-(const LinearOperator& first, const LinearOperator& second)
{
    return first + (-1 * second);
}

LinearOperator operator-(const LinearOperator& linearOperator)
{
    return -1 * linearOperator;
}

LinearOperator operator*(SReal factor, const LinearOperator& linearOperator)
{
    if (linearOperator.isZero())
    {
        return linearOperator;
    }
    return { linearOperator.graph(), linearOperator.seed(), linearOperator.graph()->scale(factor, linearOperator.output()) };
}

LinearOperator substitute(const LinearOperator& linearOperator, const Field& replaced, const Field& replacement)
{
    if (linearOperator.isZero())
    {
        return linearOperator;
    }

    const NodePtr output = linearOperator.graph()->substitute(linearOperator.output(), { { replaced.node().get(), replacement.node() } });
    return { linearOperator.graph(), linearOperator.seed(), output };
}

}  // namespace sofa::simulation::expression
