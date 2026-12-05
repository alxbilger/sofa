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
#include <sofa/simulation/expression/Differentiation.h>
#include <sofa/simulation/expression/impl/Rules.h>

#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace sofa::simulation::expression
{

namespace
{

void checkIsAVariable(const Field& variable)
{
    if (variable.isNull() || variable.node()->operation != Operation::Variable)
    {
        throw std::invalid_argument("expression: differentiation is only supported with respect to a variable");
    }
}

/// The nodes (in topological order) which depend on the variable, and the variable itself.
std::unordered_set<const Node*> nodesDependingOn(const type::vector<const Node*>& topologicalOrder, const Node* variable)
{
    std::unordered_set<const Node*> depending { variable };

    for (const Node* node : topologicalOrder)
    {
        for (const auto& input : node->inputs)
        {
            if (depending.contains(input.get()))
            {
                depending.insert(node);
                break;
            }
        }
    }
    return depending;
}

/**
 * Forward sweep: the tangent of @p root when @p variable moves along @p tangent. nullptr means zero.
 * The nodes are visited from the inputs to the root; each one gets its tangent from the tangents
 * of its inputs (forwardRule). The nodes which do not depend on the variable are skipped.
 */
NodePtr forwardSweep(Graph& graph, const NodePtr& root, const Node* variable, const NodePtr& tangent,
                     const DifferentiationOptions& options)
{
    std::unordered_map<const Node*, NodePtr> tangentOf { { variable, tangent } };

    for (const Node* node : topologicalOrder({ root }, false))
    {
        if (node == variable)
        {
            continue;
        }

        type::vector<NodePtr> inputTangents;
        bool anInputMoves = false;
        for (const auto& input : node->inputs)
        {
            const auto known = tangentOf.find(input.get());
            inputTangents.push_back(known != tangentOf.end() ? known->second : nullptr);
            anInputMoves = anInputMoves || inputTangents.back() != nullptr;
        }

        if (!anInputMoves)
        {
            continue;
        }

        if (NodePtr nodeTangent = forwardRule(graph, *node, inputTangents, options))
        {
            tangentOf[node] = nodeTangent;
        }
    }

    const auto rootTangent = tangentOf.find(root.get());
    return rootTangent != tangentOf.end() ? rootTangent->second : nullptr;
}

/**
 * Reverse sweep: the cotangent on @p variable of the cotangent @p seed placed on @p root.
 * The nodes are visited from the root to the inputs; each one sums the contributions it received,
 * and gives a contribution to each of its inputs (reverseRule). Only the nodes depending on the
 * variable are visited.
 */
NodePtr reverseSweep(Graph& graph, const NodePtr& root, const NodePtr& variable, const NodePtr& seed,
                     const DifferentiationOptions& options)
{
    const auto order = topologicalOrder({ root }, false);
    const auto dependingOnTheVariable = nodesDependingOn(order, variable.get());

    std::unordered_map<const Node*, type::vector<NodePtr>> contributionsTo;
    contributionsTo[root.get()].push_back(seed);

    for (auto reverse = order.rbegin(); reverse != order.rend(); ++reverse)
    {
        const Node* node = *reverse;
        if (node == variable.get() || !dependingOnTheVariable.contains(node))
        {
            continue;
        }

        const auto received = contributionsTo.find(node);
        if (received == contributionsTo.end())
        {
            continue;
        }

        const NodePtr nodeCotangent = graph.sum(received->second);
        const auto contributions = reverseRule(graph, *node, nodeCotangent);

        for (std::size_t position = 0; position < node->inputs.size(); ++position)
        {
            const Node* input = node->inputs[position].get();
            if (!dependingOnTheVariable.contains(input))
            {
                continue;
            }

            if (contributions[position].missing)
            {
                handleMissingRule(*node, contributions[position].missing, options);
                continue;
            }

            const NodePtr& contribution = contributions[position].value;
            if (contribution && !contribution->isZero())
            {
                contributionsTo[input].push_back(contribution);
            }
        }
    }

    // the result is dual to the variable, and always covers its states (zero where nothing contributes)
    const Space dualSpace = variable->space == Space::Cotangent ? Space::Tangent : Space::Cotangent;
    type::vector<NodePtr> terms { graph.zero(dualSpace, variable->states) };

    const auto toTheVariable = contributionsTo.find(variable.get());
    if (toTheVariable != contributionsTo.end())
    {
        terms.insert(terms.end(), toTheVariable->second.begin(), toTheVariable->second.end());
    }
    return graph.sum(terms);
}

}  // namespace


Field gradient(const Scalar& scalar, const Field& variable, const DifferentiationOptions& options)
{
    checkIsAVariable(variable);
    Graph& graph = *scalar.graph();
    return { scalar.graph(), reverseSweep(graph, scalar.node(), variable.node(), graph.constant(1), options) };
}

LinearOperator gradient(const Field& field, const Field& variable, const DifferentiationOptions& options)
{
    checkIsAVariable(variable);
    Graph& graph = *field.graph();
    const NodePtr seed = graph.freshVariable(tangentSpaceOf(variable.space()), variable.node()->states, "d" + variable.node()->name);
    return { field.graph(), seed, forwardSweep(graph, field.node(), variable.node().get(), seed, options) };
}

Field jacobianVectorProduct(const Field& field, const Field& variable, const Field& tangent, const DifferentiationOptions& options)
{
    checkIsAVariable(variable);
    Graph& graph = *field.graph();
    const NodePtr product = forwardSweep(graph, field.node(), variable.node().get(), tangent.node(), options);
    return { field.graph(), product ? product : graph.zero(tangentSpaceOf(field.space()), field.node()->states) };
}

Field vectorJacobianProduct(const Field& field, const Field& variable, const Field& cotangent, const DifferentiationOptions& options)
{
    checkIsAVariable(variable);
    Graph& graph = *field.graph();
    return { field.graph(), reverseSweep(graph, field.node(), variable.node(), cotangent.node(), options) };
}

LinearOperator transpose(const LinearOperator& linearOperator, const DifferentiationOptions& options)
{
    Graph& graph = *linearOperator.graph();
    const StateList states = linearOperator.isZero() ? StateList {} : linearOperator.output()->states;
    const NodePtr seed = graph.freshVariable(Space::Tangent, states, "adjoint");

    if (linearOperator.isZero())
    {
        return { linearOperator.graph(), seed, nullptr };
    }

    // the operator is linear in its seed: its vector-Jacobian product with respect to the seed is its adjoint
    return { linearOperator.graph(), seed, reverseSweep(graph, linearOperator.output(), linearOperator.seed(), seed, options) };
}

}  // namespace sofa::simulation::expression
