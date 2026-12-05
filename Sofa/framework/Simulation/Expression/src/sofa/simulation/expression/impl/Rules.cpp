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
#include <sofa/simulation/expression/impl/Rules.h>

namespace sofa::simulation::expression
{

Space tangentSpaceOf(Space space)
{
    return space == Space::Point ? Space::Tangent : space;
}

void handleMissingRule(const Node& node, const std::string& reason, const DiffOptions& options)
{
    const std::string message = "expression: no differentiation rule for " + node.label() + ": " + reason;
    if (options.missingRulePolicy == MissingRulePolicy::Throw)
    {
        throw MissingRuleError(message);
    }
    if (options.neglectedTerms)
    {
        options.neglectedTerms->push_back(message);
    }
}

namespace
{
/// Sum of the non-null terms, nullptr if all are null.
NodePtr sumOf(Graph& g, const type::vector<NodePtr>& terms)
{
    type::vector<NodePtr> nonNull;
    for (const auto& t : terms)
    {
        if (t) nonNull.push_back(t);
    }
    return nonNull.empty() ? nullptr : g.sum(nonNull);
}
}  // namespace

NodePtr jvpRule(Graph& g, const Node& n, const type::vector<NodePtr>& d, const DiffOptions& options)
{
    const auto& in = n.inputs;
    auto missing = [&](std::size_t i, const char* reason)
    {
        if (d[i]) handleMissingRule(n, reason, options);
    };

    switch (n.operation)
    {
        case Operation::Variable:
        case Operation::Zero:
        case Operation::Constant:
            return nullptr;

        case Operation::Join:
        {
            type::vector<NodePtr> pieces;
            for (std::size_t i = 0; i < in.size(); ++i)
            {
                pieces.push_back(d[i] ? d[i] : g.zero(tangentSpaceOf(in[i]->space), in[i]->states));
            }
            return g.join(pieces);
        }
        case Operation::Sum:
            return sumOf(g, d);

        case Operation::Scale:
            return d[0] ? g.scale(n.factor, d[0]) : nullptr;

        case Operation::Retract:
            // differential of x (+) t taken as the identity (exact on vector spaces; the usual
            // first-order approximation on Lie groups)
            return sumOf(g, { d[0], d[1] });

        case Operation::Project:
            return d[0] ? g.project(d[0]) : nullptr;

        case Operation::SquaredNorm:
            // 2 u.du is a Euclidean product of two (co)tangents, not a dot product of a cotangent
            // and a tangent: use dot(c, t) for a scalar to differentiate
            missing(0, "derivative of a squared norm (Euclidean, not a dot product)");
            return nullptr;

        case Operation::Dot:
            // d<c, t> = <dc, t> + <c, dt>
            return sumOf(g, { d[0] ? g.dot(d[0], in[1]) : nullptr, d[1] ? g.dot(in[0], d[1]) : nullptr });

        case Operation::Map:
            // d phi(x) = J dx
            return d[0] ? g.pushforward(n.mapping, in[0], d[0]) : nullptr;

        case Operation::Pushforward:
            // d(J(x) t) = J dt + (dJ/dx . dx) t
            missing(0, "derivative of the pushforward with respect to the point (second derivative of the map applied to two tangents)");
            return d[1] ? g.pushforward(n.mapping, in[0], d[1]) : nullptr;

        case Operation::Pullback:
            // d(J(x)^T c) = J^T dc + d(J^T c)/dx . dx
            return sumOf(g, {
                d[1] ? g.pullback(n.mapping, in[0], d[1]) : nullptr,
                d[0] ? g.pullbackDerivative(n.mapping, in[0], in[1], d[0]) : nullptr });

        case Operation::PullbackDerivative:
            // bilinear in (c, t)
            missing(0, "third derivative of the map");
            return sumOf(g, {
                d[2] ? g.pullbackDerivative(n.mapping, in[0], in[1], d[2]) : nullptr,
                d[1] ? g.pullbackDerivative(n.mapping, in[0], d[1], in[2]) : nullptr });

        case Operation::Value:
            // d psi(y) = <grad psi(y), dy>; the value does not depend on the rate
            return d[0] ? g.dot(g.gradient(n.scalarFunction, in[0], in[1]), d[0]) : nullptr;

        case Operation::Gradient:
            // dg = dg/dy dy + dg/dr dr
            return sumOf(g, {
                d[0] ? g.gradientDerivative(n.scalarFunction, in[0], in[1], d[0], 1, 0) : nullptr,
                d[1] ? g.gradientDerivative(n.scalarFunction, in[0], in[1], d[1], 0, 1) : nullptr });

        case Operation::GradientDerivative:
            // linear in t
            missing(0, "third derivative of the scalar function");
            missing(1, "derivative of dg/dr with respect to the rate");
            return d[2] ? g.gradientDerivative(n.scalarFunction, in[0], in[1], d[2], n.factor, n.secondFactor) : nullptr;

        case Operation::MetricProduct:
            // linear in t
            missing(0, "derivative of the metric with respect to the point");
            return d[1] ? g.metricProduct(n.metric, in[0], d[1]) : nullptr;
    }
    return nullptr;
}

type::vector<VjpContribution> vjpRule(Graph& g, const Node& n, const NodePtr& ct)
{
    const auto& in = n.inputs;
    type::vector<VjpContribution> result(in.size());

    switch (n.operation)
    {
        case Operation::Variable:
        case Operation::Zero:
        case Operation::Constant:
            break;

        case Operation::Join:
        case Operation::Sum:
            // each input only reads the states it lives on
            for (auto& r : result) r.value = ct;
            break;

        case Operation::Scale:
            result[0].value = g.scale(n.factor, ct);
            break;

        case Operation::Retract:
            result[0].value = ct;
            result[1].value = ct;
            break;

        case Operation::Project:
            result[0].value = g.project(ct);
            break;

        case Operation::SquaredNorm:
            result[0].missing = "derivative of a squared norm (Euclidean, not a dot product)";
            break;

        case Operation::Dot:
            // s <c, t>: c <- s t, t <- s c
            if (ct->operation == Operation::Constant)
            {
                result[0].value = g.scale(ct->factor, in[1]);
                result[1].value = g.scale(ct->factor, in[0]);
            }
            else
            {
                result[0].missing = result[1].missing = "non-constant cotangent of a scalar";
            }
            break;

        case Operation::Map:
            result[0].value = g.pullback(n.mapping, in[0], ct);
            break;

        case Operation::Pushforward:
            result[0].missing = "derivative of the pushforward with respect to the point";
            result[1].value = g.pullback(n.mapping, in[0], ct);
            break;

        case Operation::Pullback:
            result[0].value = g.pullbackDerivative(n.mapping, in[0], in[1], ct); // symmetric
            result[1].value = g.pushforward(n.mapping, in[0], ct);
            break;

        case Operation::PullbackDerivative:
            result[0].missing = "third derivative of the map";
            result[1].missing = "derivative of the pullback derivative with respect to the cotangent";
            result[2].value = g.pullbackDerivative(n.mapping, in[0], in[1], ct); // symmetric
            break;

        case Operation::Value:
            // the cotangent of a scalar is a scalar: only constant seeds are supported for now
            if (ct->operation == Operation::Constant)
            {
                result[0].value = g.scale(ct->factor, g.gradient(n.scalarFunction, in[0], in[1]));
            }
            else
            {
                result[0].missing = "non-constant cotangent of a scalar value";
            }
            // the value does not depend on the rate
            break;

        case Operation::Gradient:
            result[0].value = g.gradientDerivative(n.scalarFunction, in[0], in[1], ct, 1, 0); // symmetric
            result[1].value = g.gradientDerivative(n.scalarFunction, in[0], in[1], ct, 0, 1); // assumed symmetric
            break;

        case Operation::GradientDerivative:
            result[0].missing = "third derivative of the scalar function";
            result[1].missing = "derivative of dg/dr with respect to the rate";
            result[2].value = g.gradientDerivative(n.scalarFunction, in[0], in[1], ct, n.factor, n.secondFactor);
            break;

        case Operation::MetricProduct:
            result[0].missing = "derivative of the metric with respect to the point";
            result[1].value = g.metricProduct(n.metric, in[0], ct); // symmetric
            break;
    }
    return result;
}

}  // namespace sofa::simulation::expression
