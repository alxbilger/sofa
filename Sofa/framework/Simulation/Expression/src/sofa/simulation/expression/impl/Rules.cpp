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

void handleMissingRule(const Node& node, const std::string& reason, const DifferentiationOptions& options)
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

/// The sum of the terms which are not null; null if they all are.
NodePtr sumOfTheNonNull(Graph& graph, const type::vector<NodePtr>& terms)
{
    type::vector<NodePtr> nonNull;
    for (const auto& term : terms)
    {
        if (term)
        {
            nonNull.push_back(term);
        }
    }
    return nonNull.empty() ? nullptr : graph.sum(nonNull);
}

/// The input moves (its tangent is not null), but its derivative has no rule.
void reportIfTheInputMoves(const Node& node, const type::vector<NodePtr>& inputTangents, std::size_t position,
                           const char* reason, const DifferentiationOptions& options)
{
    if (inputTangents[position])
    {
        handleMissingRule(node, reason, options);
    }
}

}  // namespace


/*****************************************************************************************
 * Forward mode: the tangent of the output, from the tangents of the inputs
 *****************************************************************************************/

NodePtr forwardRule(Graph& graph, const Node& node, const type::vector<NodePtr>& inputTangents,
                    const DifferentiationOptions& options)
{
    const auto& inputs = node.inputs;
    const auto& tangentOf = inputTangents; // tangentOf[i]: the tangent of inputs[i], null if it does not move

    switch (node.operation)
    {
        case Operation::Variable:
        case Operation::Zero:
        case Operation::Constant:
            return nullptr;

        case Operation::Join:
        {
            type::vector<NodePtr> pieces;
            for (std::size_t position = 0; position < inputs.size(); ++position)
            {
                const NodePtr& input = inputs[position];
                pieces.push_back(tangentOf[position] ? tangentOf[position] : graph.zero(tangentSpaceOf(input->space), input->states));
            }
            return graph.join(pieces);
        }

        case Operation::Sum:
            return sumOfTheNonNull(graph, tangentOf);

        case Operation::Scale:
            return tangentOf[0] ? graph.scale(node.factor, tangentOf[0]) : nullptr;

        case Operation::Retract:
            // the differential of x (+) t is taken as the identity (exact on vector spaces; the
            // usual first-order approximation on Lie groups)
            return sumOfTheNonNull(graph, { tangentOf[0], tangentOf[1] });

        case Operation::Project:
            return tangentOf[0] ? graph.project(tangentOf[0]) : nullptr;

        case Operation::SquaredNorm:
            // 2 u.du is a Euclidean product of two (co)tangents, not a dot product of a cotangent
            // and a tangent: use dot(c, t) for a scalar to differentiate
            reportIfTheInputMoves(node, tangentOf, 0, "derivative of a squared norm (Euclidean, not a dot product)", options);
            return nullptr;

        case Operation::Dot:
        {
            // d<c, t> = <dc, t> + <c, dt>
            const NodePtr& cotangent = inputs[0];
            const NodePtr& tangent = inputs[1];
            return sumOfTheNonNull(graph, {
                tangentOf[0] ? graph.dot(tangentOf[0], tangent) : nullptr,
                tangentOf[1] ? graph.dot(cotangent, tangentOf[1]) : nullptr });
        }

        case Operation::Map:
            // d phi(x) = J(x) dx
            return tangentOf[0] ? graph.pushforward(node.mapping, inputs[0], tangentOf[0]) : nullptr;

        case Operation::Pushforward:
            // d(J(x) t) = J(x) dt + (dJ/dx dx) t: the second term has no rule
            reportIfTheInputMoves(node, tangentOf, 0, "derivative of the pushforward with respect to the point "
                                                      "(second derivative of the map applied to two tangents)", options);
            return tangentOf[1] ? graph.pushforward(node.mapping, inputs[0], tangentOf[1]) : nullptr;

        case Operation::Pullback:
        {
            // d(J(x)^T c) = J(x)^T dc + d(J^T c)/dx dx
            const NodePtr& point = inputs[0];
            const NodePtr& cotangent = inputs[1];
            return sumOfTheNonNull(graph, {
                tangentOf[1] ? graph.pullback(node.mapping, point, tangentOf[1]) : nullptr,
                tangentOf[0] ? graph.pullbackDerivative(node.mapping, point, cotangent, tangentOf[0]) : nullptr });
        }

        case Operation::PullbackDerivative:
        {
            // bilinear in (c, t); the derivative with respect to the point is a third derivative
            const NodePtr& point = inputs[0];
            const NodePtr& cotangent = inputs[1];
            const NodePtr& tangent = inputs[2];
            reportIfTheInputMoves(node, tangentOf, 0, "third derivative of the map", options);
            return sumOfTheNonNull(graph, {
                tangentOf[2] ? graph.pullbackDerivative(node.mapping, point, cotangent, tangentOf[2]) : nullptr,
                tangentOf[1] ? graph.pullbackDerivative(node.mapping, point, tangentOf[1], tangent) : nullptr });
        }

        case Operation::Value:
            // d psi(y) = <grad psi(y), dy>; the value does not depend on the rate
            return tangentOf[0] ? graph.dot(graph.gradient(node.scalarFunction, inputs[0], inputs[1]), tangentOf[0]) : nullptr;

        case Operation::Gradient:
        {
            // dg = dg/dy dy + dg/dr dr
            const NodePtr& point = inputs[0];
            const NodePtr& rate = inputs[1];
            return sumOfTheNonNull(graph, {
                tangentOf[0] ? graph.gradientDerivative(node.scalarFunction, point, rate, tangentOf[0], 1, 0) : nullptr,
                tangentOf[1] ? graph.gradientDerivative(node.scalarFunction, point, rate, tangentOf[1], 0, 1) : nullptr });
        }

        case Operation::GradientDerivative:
            // linear in t; the derivatives with respect to the point and the rate are third derivatives
            reportIfTheInputMoves(node, tangentOf, 0, "third derivative of the scalar function", options);
            reportIfTheInputMoves(node, tangentOf, 1, "derivative of dg/dr with respect to the rate", options);
            return tangentOf[2] ? graph.gradientDerivative(node.scalarFunction, inputs[0], inputs[1], tangentOf[2],
                                                           node.factor, node.secondFactor)
                                : nullptr;

        case Operation::MetricProduct:
            // linear in t
            reportIfTheInputMoves(node, tangentOf, 0, "derivative of the metric with respect to the point", options);
            return tangentOf[1] ? graph.metricProduct(node.metric, inputs[0], tangentOf[1]) : nullptr;
    }
    return nullptr;
}


/*****************************************************************************************
 * Reverse mode: the cotangents of the inputs, from the cotangent of the output
 *****************************************************************************************/

type::vector<ReverseRuleContribution> reverseRule(Graph& graph, const Node& node, const NodePtr& outputCotangent)
{
    const auto& inputs = node.inputs;
    type::vector<ReverseRuleContribution> contributionTo(inputs.size()); // contributionTo[i]: to the cotangent of inputs[i]

    switch (node.operation)
    {
        case Operation::Variable:
        case Operation::Zero:
        case Operation::Constant:
            break;

        case Operation::Join:
        case Operation::Sum:
            // each input only reads the states it lives on
            for (auto& contribution : contributionTo)
            {
                contribution.value = outputCotangent;
            }
            break;

        case Operation::Scale:
            contributionTo[0].value = graph.scale(node.factor, outputCotangent);
            break;

        case Operation::Retract:
            contributionTo[0].value = outputCotangent;
            contributionTo[1].value = outputCotangent;
            break;

        case Operation::Project:
            contributionTo[0].value = graph.project(outputCotangent); // P is symmetric
            break;

        case Operation::SquaredNorm:
            contributionTo[0].missing = "derivative of a squared norm (Euclidean, not a dot product)";
            break;

        case Operation::Dot:
        {
            // s <c, t>: c <- s t, t <- s c. The cotangent of a scalar is a scalar: only a constant is supported.
            if (outputCotangent->operation != Operation::Constant)
            {
                contributionTo[0].missing = "non-constant cotangent of a scalar";
                contributionTo[1].missing = "non-constant cotangent of a scalar";
                break;
            }
            const SReal factor = outputCotangent->factor;
            contributionTo[0].value = graph.scale(factor, inputs[1]);
            contributionTo[1].value = graph.scale(factor, inputs[0]);
            break;
        }

        case Operation::Map:
            contributionTo[0].value = graph.pullback(node.mapping, inputs[0], outputCotangent);
            break;

        case Operation::Pushforward:
            contributionTo[0].missing = "derivative of the pushforward with respect to the point";
            contributionTo[1].value = graph.pullback(node.mapping, inputs[0], outputCotangent);
            break;

        case Operation::Pullback:
            contributionTo[0].value = graph.pullbackDerivative(node.mapping, inputs[0], inputs[1], outputCotangent); // symmetric
            contributionTo[1].value = graph.pushforward(node.mapping, inputs[0], outputCotangent);
            break;

        case Operation::PullbackDerivative:
            contributionTo[0].missing = "third derivative of the map";
            contributionTo[1].missing = "derivative of the pullback derivative with respect to the cotangent";
            contributionTo[2].value = graph.pullbackDerivative(node.mapping, inputs[0], inputs[1], outputCotangent); // symmetric
            break;

        case Operation::Value:
            // The cotangent of a scalar is a scalar: only a constant is supported.
            // The value does not depend on the rate: no contribution to it.
            if (outputCotangent->operation != Operation::Constant)
            {
                contributionTo[0].missing = "non-constant cotangent of a scalar value";
                break;
            }
            contributionTo[0].value = graph.scale(outputCotangent->factor, graph.gradient(node.scalarFunction, inputs[0], inputs[1]));
            break;

        case Operation::Gradient:
            contributionTo[0].value = graph.gradientDerivative(node.scalarFunction, inputs[0], inputs[1], outputCotangent, 1, 0); // symmetric
            contributionTo[1].value = graph.gradientDerivative(node.scalarFunction, inputs[0], inputs[1], outputCotangent, 0, 1); // assumed symmetric
            break;

        case Operation::GradientDerivative:
            contributionTo[0].missing = "third derivative of the scalar function";
            contributionTo[1].missing = "derivative of dg/dr with respect to the rate";
            contributionTo[2].value = graph.gradientDerivative(node.scalarFunction, inputs[0], inputs[1], outputCotangent,
                                                               node.factor, node.secondFactor);
            break;

        case Operation::MetricProduct:
            contributionTo[0].missing = "derivative of the metric with respect to the point";
            contributionTo[1].value = graph.metricProduct(node.metric, inputs[0], outputCotangent); // symmetric
            break;
    }

    return contributionTo;
}

}  // namespace sofa::simulation::expression
