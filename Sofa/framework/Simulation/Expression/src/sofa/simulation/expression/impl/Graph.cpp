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
#include <sofa/simulation/expression/impl/Graph.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>
#include <sofa/core/behavior/BaseMechanicalState.h>

#include <algorithm>
#include <set>
#include <stdexcept>
#include <unordered_set>

namespace sofa::simulation::expression
{

const char* toString(Operation operation)
{
    switch (operation)
    {
        case Operation::Variable:           return "Variable";
        case Operation::Zero:               return "Zero";
        case Operation::Constant:           return "Constant";
        case Operation::Join:               return "Join";
        case Operation::Sum:                return "Sum";
        case Operation::Scale:              return "Scale";
        case Operation::Retract:            return "Retract";
        case Operation::Project:            return "Project";
        case Operation::SquaredNorm:        return "SquaredNorm";
        case Operation::Dot:                return "Dot";
        case Operation::Map:                return "Map";
        case Operation::Pushforward:        return "Pushforward";
        case Operation::Pullback:           return "Pullback";
        case Operation::PullbackDerivative: return "PullbackDerivative";
        case Operation::Value:              return "Value";
        case Operation::Gradient:           return "Gradient";
        case Operation::GradientDerivative: return "GradientDerivative";
        case Operation::MetricProduct:      return "MetricProduct";
    }
    return "?";
}

std::string Node::label() const
{
    std::string text = toString(operation);

    if (mapping)
    {
        text += "[" + mapping->getName() + "]";
    }
    if (scalarFunction)
    {
        text += "[" + scalarFunction->getName() + "]";
    }
    if (metric)
    {
        text += "[" + metric->getName() + "]";
    }
    if (operation == Operation::Variable)
    {
        text += "<" + name + ">";
    }

    return text;
}

namespace
{

StateList sortedWithoutDuplicates(StateList states)
{
    std::sort(states.begin(), states.end());
    states.erase(std::unique(states.begin(), states.end()), states.end());
    return states;
}

StateList statesOf(core::behavior::StateAccessor* component)
{
    StateList states;
    for (auto* state : component->getMechanicalStates())
    {
        states.push_back(state);
    }
    return sortedWithoutDuplicates(states);
}

StateList statesOf(const type::vector<core::behavior::BaseMechanicalState*>& states)
{
    return sortedWithoutDuplicates(states);
}

/// A node written as factor * unscaled.
struct ScaledNode
{
    SReal factor;
    NodePtr unscaled;
};

ScaledNode withItsFactorApart(const NodePtr& node)
{
    if (node->operation == Operation::Scale)
    {
        return { node->factor, node->inputs[0] };
    }
    return { 1, node };
}

void sortByCreationOrder(type::vector<NodePtr>& nodes)
{
    std::sort(nodes.begin(), nodes.end(), [](const NodePtr& first, const NodePtr& second) { return first->id < second->id; });
}

/**
 * Terms of a sum which can be collected into one term have the same kind:
 * - the same node: a n + b n = (a + b) n;
 * - two GradientDerivative of the same Gradient, applied to the same tangent: one call of addDForce.
 */
struct TermKind
{
    const Node* node;
    const Node* tangent;

    auto operator<=>(const TermKind&) const = default;
};

TermKind kindOf(const NodePtr& term)
{
    if (term->operation == Operation::GradientDerivative)
    {
        return { term->linearization.get(), term->inputs[2].get() };
    }
    return { term.get(), nullptr };
}

/// The kinds of the terms of a term, through its nested sums.
void addTheKindsIn(const NodePtr& term, std::set<TermKind>& kinds)
{
    const NodePtr& unscaled = withItsFactorApart(term).unscaled;
    if (unscaled->isZero())
    {
        return;
    }

    if (unscaled->operation != Operation::Sum)
    {
        kinds.insert(kindOf(unscaled));
        return;
    }

    for (const auto& nestedTerm : unscaled->inputs)
    {
        addTheKindsIn(nestedTerm, kinds);
    }
}

void visitInTopologicalOrder(const Node* node, bool withLinearizations, std::unordered_set<const Node*>& visited,
                             type::vector<const Node*>& order)
{
    if (!node || !visited.insert(node).second)
    {
        return;
    }

    for (const auto& input : node->inputs)
    {
        visitInTopologicalOrder(input.get(), withLinearizations, visited, order);
    }
    if (withLinearizations)
    {
        visitInTopologicalOrder(node->linearization.get(), withLinearizations, visited, order);
    }

    order.push_back(node);
}

}  // namespace


StateList unionOf(const StateList& first, const StateList& second)
{
    StateList result;
    std::set_union(first.begin(), first.end(), second.begin(), second.end(), std::back_inserter(result));
    return result;
}

type::vector<const Node*> topologicalOrder(const type::vector<NodePtr>& roots, bool withLinearizations)
{
    type::vector<const Node*> order;
    std::unordered_set<const Node*> visited;

    for (const auto& root : roots)
    {
        visitInTopologicalOrder(root.get(), withLinearizations, visited, order);
    }
    return order;
}


/*****************************************************************************************
 * Leaves
 *****************************************************************************************/

NodePtr Graph::make(Node&& node)
{
    Key key { node.operation, node.space, nullptr, {}, node.states, node.factor, node.secondFactor, node.name };

    if (node.mapping)
    {
        key.component = node.mapping;
    }
    else if (node.scalarFunction)
    {
        key.component = node.scalarFunction;
    }
    else
    {
        key.component = node.metric;
    }

    for (const auto& input : node.inputs)
    {
        key.inputs.push_back(input.get());
    }

    const auto existing = m_nodes.find(key);
    if (existing != m_nodes.end())
    {
        return existing->second;
    }

    node.id = m_nodes.size();
    auto created = std::make_shared<const Node>(std::move(node));
    m_nodes.emplace(std::move(key), created);
    return created;
}

NodePtr Graph::variable(Space space, const StateList& states, const std::string& name)
{
    Node node;
    node.operation = Operation::Variable;
    node.space = space;
    node.states = sortedWithoutDuplicates(states);
    node.name = name;
    return make(std::move(node));
}

NodePtr Graph::freshVariable(Space space, const StateList& states, const std::string& prefix)
{
    return variable(space, states, prefix + "#" + std::to_string(m_numberOfFreshVariables++));
}

NodePtr Graph::zero(Space space, const StateList& states)
{
    if (space == Space::Scalar)
    {
        return constant(0);
    }

    Node node;
    node.operation = Operation::Zero;
    node.space = space;
    node.states = sortedWithoutDuplicates(states);
    return make(std::move(node));
}

NodePtr Graph::constant(SReal value)
{
    Node node;
    node.operation = Operation::Constant;
    node.factor = value;
    return make(std::move(node));
}


/*****************************************************************************************
 * Operations on vectors
 *****************************************************************************************/

NodePtr Graph::join(const type::vector<NodePtr>& pieces)
{
    if (pieces.size() == 1)
    {
        return pieces.front();
    }

    Node node;
    node.operation = Operation::Join;
    node.space = pieces.at(0)->space;

    for (const auto& piece : pieces)
    {
        const StateList states = unionOf(node.states, piece->states);
        const bool isOnOtherStates = states.size() == node.states.size() + piece->states.size();
        if (piece->space != node.space || !isOnOtherStates)
        {
            throw std::invalid_argument("expression: join of fields of different spaces, or on the same states");
        }
        node.states = states;
    }

    node.inputs = pieces;
    sortByCreationOrder(node.inputs);
    return make(std::move(node));
}

NodePtr Graph::sum(const type::vector<NodePtr>& terms)
{
    // 1. The sum lives on the union of the states of its terms
    const Space space = terms.at(0)->space;
    StateList domain;
    for (const auto& term : terms)
    {
        if (term->space != space)
        {
            throw std::invalid_argument("expression: sum of expressions of different spaces");
        }
        domain = unionOf(domain, term->states);
    }

    // 2. The zeros are dropped, the constants are added, and the like terms are collected
    type::vector<NodePtr> keptTerms;
    SReal sumOfTheConstants = 0;
    for (const auto& term : terms)
    {
        if (term->operation == Operation::Constant)
        {
            sumOfTheConstants += term->factor;
        }
        else if (!term->isZero())
        {
            keptTerms.push_back(term);
        }
    }
    if (sumOfTheConstants != 0)
    {
        keptTerms.push_back(constant(sumOfTheConstants));
    }

    keptTerms = collectLikeTerms(keptTerms);
    if (keptTerms.empty())
    {
        return zero(space, domain);
    }

    // 3. A common factor goes out: a u + a v = a (u + v)
    const SReal commonFactor = withItsFactorApart(keptTerms.front()).factor;
    const bool allHaveTheCommonFactor = std::all_of(keptTerms.begin(), keptTerms.end(),
        [&](const NodePtr& term) { return withItsFactorApart(term).factor == commonFactor; });

    if (keptTerms.size() > 1 && commonFactor != 1 && allHaveTheCommonFactor)
    {
        type::vector<NodePtr> unscaledTerms { zero(space, domain) }; // keeps the domain
        for (const auto& term : keptTerms)
        {
            unscaledTerms.push_back(term->inputs[0]);
        }
        return scale(commonFactor, sum(unscaledTerms));
    }

    // 4. The domain is kept: zero on the states no term covers
    StateList covered;
    for (const auto& term : keptTerms)
    {
        covered = unionOf(covered, term->states);
    }
    if (covered != domain)
    {
        StateList missing;
        std::set_difference(domain.begin(), domain.end(), covered.begin(), covered.end(), std::back_inserter(missing));
        keptTerms.push_back(zero(space, missing));
    }

    if (keptTerms.size() == 1)
    {
        return keptTerms.front();
    }

    Node node;
    node.operation = Operation::Sum;
    node.space = space;
    node.states = domain;
    node.inputs = keptTerms;
    sortByCreationOrder(node.inputs);
    return make(std::move(node));
}

/**
 * Collects the terms of a sum which differ only by their factors:
 * - a n + b n = (a + b) n;
 * - a GD<a1,b1>(t) + b GD<a2,b2>(t) = GD<a a1 + b a2, a b1 + b b2>(t), for the same scalar function
 *   at the same point: one call of addDForce, with a kFactor and a bFactor.
 *
 * A nested sum is expanded only if it has such a term in common with the other terms. Otherwise it
 * is kept, so that it is computed once if it is shared.
 */
type::vector<NodePtr> Graph::collectLikeTerms(const type::vector<NodePtr>& terms)
{
    type::vector<ScaledNode> scaledTerms;
    for (const auto& term : terms)
    {
        scaledTerms.push_back(withItsFactorApart(term));
    }

    // 1. The nested sums having a kind of term in common with another term are expanded
    bool aSumWasExpanded = true;
    while (aSumWasExpanded)
    {
        aSumWasExpanded = false;

        type::vector<std::set<TermKind>> kindsOfEachTerm(scaledTerms.size());
        std::map<TermKind, int> numberOfTermsWithTheKind;
        for (std::size_t index = 0; index < scaledTerms.size(); ++index)
        {
            addTheKindsIn(scaledTerms[index].unscaled, kindsOfEachTerm[index]);
            for (const auto& kind : kindsOfEachTerm[index])
            {
                ++numberOfTermsWithTheKind[kind];
            }
        }

        for (std::size_t index = 0; index < scaledTerms.size(); ++index)
        {
            const ScaledNode term = scaledTerms[index];
            if (term.unscaled->operation != Operation::Sum)
            {
                continue;
            }

            const auto& kinds = kindsOfEachTerm[index];
            const bool hasAKindInCommon = std::any_of(kinds.begin(), kinds.end(),
                [&](const TermKind& kind) { return numberOfTermsWithTheKind[kind] > 1; });
            if (!hasAKindInCommon)
            {
                continue;
            }

            scaledTerms.erase(scaledTerms.begin() + index);
            for (const auto& nestedTerm : term.unscaled->inputs)
            {
                const ScaledNode nested = withItsFactorApart(nestedTerm);
                scaledTerms.push_back({ term.factor * nested.factor, nested.unscaled });
            }
            aSumWasExpanded = true;
            break;
        }
    }

    // 2. The terms of the same kind are grouped, and their factors added
    struct Group
    {
        TermKind kind;
        NodePtr firstNode;
        SReal factor { 0 };
        SReal hessianFactor { 0 };        ///< of a GradientDerivative
        SReal rateDerivativeFactor { 0 }; ///< of a GradientDerivative
        int numberOfTerms { 0 };
    };

    type::vector<Group> groups;
    for (const auto& term : scaledTerms)
    {
        if (term.unscaled->isZero())
        {
            continue; // the domain of the sum is kept by the caller
        }

        const TermKind kind = kindOf(term.unscaled);
        auto group = std::find_if(groups.begin(), groups.end(), [&](const Group& existing) { return existing.kind == kind; });
        if (group == groups.end())
        {
            group = groups.insert(groups.end(), Group { kind, term.unscaled });
        }

        group->factor += term.factor;
        group->hessianFactor += term.factor * term.unscaled->factor;
        group->rateDerivativeFactor += term.factor * term.unscaled->secondFactor;
        ++group->numberOfTerms;
    }

    // 3. One term per group
    type::vector<NodePtr> collected;
    for (const auto& group : groups)
    {
        NodePtr term;
        const Node& first = *group.firstNode;
        if (first.operation == Operation::GradientDerivative && group.numberOfTerms > 1)
        {
            term = gradientDerivative(first.scalarFunction, first.inputs[0], first.inputs[1], first.inputs[2],
                                      group.hessianFactor, group.rateDerivativeFactor);
        }
        else
        {
            term = scale(group.factor, group.firstNode);
        }

        if (!term->isZero())
        {
            collected.push_back(term);
        }
    }
    return collected;
}

NodePtr Graph::scale(SReal factor, const NodePtr& field)
{
    if (factor == 1 || field->isZero())
    {
        return field;
    }
    if (factor == 0)
    {
        return zero(field->space, field->states);
    }
    if (field->operation == Operation::Constant)
    {
        return constant(factor * field->factor);
    }
    if (field->operation == Operation::Scale)
    {
        return scale(factor * field->factor, field->inputs[0]);
    }

    Node node;
    node.operation = Operation::Scale;
    node.space = field->space;
    node.states = field->states;
    node.inputs.assign({ field });
    node.factor = factor;
    return make(std::move(node));
}

NodePtr Graph::retract(const NodePtr& point, const NodePtr& tangent)
{
    if (point->space != Space::Point || tangent->space != Space::Tangent)
    {
        throw std::invalid_argument("expression: retract expects a point and a tangent");
    }
    if (tangent->isZero())
    {
        return point;
    }

    Node node;
    node.operation = Operation::Retract;
    node.space = Space::Point;
    node.states = point->states;
    node.inputs.assign({ point, tangent });
    return make(std::move(node));
}

NodePtr Graph::project(const NodePtr& field)
{
    // P 0 = 0, P P = P
    if (field->isZero() || field->operation == Operation::Project)
    {
        return field;
    }

    const ScaledNode projected = withItsFactorApart(field);

    Node node;
    node.operation = Operation::Project;
    node.space = field->space;
    node.states = field->states;
    node.inputs.assign({ projected.unscaled });
    return scale(projected.factor, make(std::move(node)));
}

NodePtr Graph::squaredNorm(const NodePtr& field)
{
    if (field->space == Space::Point || field->space == Space::Scalar)
    {
        throw std::invalid_argument("expression: squared norm of a point or a scalar");
    }
    if (field->isZero())
    {
        return constant(0);
    }

    Node node;
    node.operation = Operation::SquaredNorm;
    node.inputs.assign({ field });
    return make(std::move(node));
}

NodePtr Graph::dot(const NodePtr& cotangent, const NodePtr& tangent)
{
    if (cotangent->space == Space::Tangent && tangent->space == Space::Cotangent)
    {
        return dot(tangent, cotangent);
    }
    if (cotangent->space != Space::Cotangent || tangent->space != Space::Tangent)
    {
        throw std::invalid_argument("expression: a dot product pairs a cotangent and a tangent");
    }
    if (cotangent->isZero() || tangent->isZero())
    {
        return constant(0);
    }

    const ScaledNode scaledCotangent = withItsFactorApart(cotangent);
    const ScaledNode scaledTangent = withItsFactorApart(tangent);

    Node node;
    node.operation = Operation::Dot;
    node.inputs.assign({ scaledCotangent.unscaled, scaledTangent.unscaled });
    return scale(scaledCotangent.factor * scaledTangent.factor, make(std::move(node)));
}


/*****************************************************************************************
 * Calls of a mapping
 *****************************************************************************************/

NodePtr Graph::map(core::BaseMapping* mapping, const NodePtr& point)
{
    Node node;
    node.operation = Operation::Map;
    node.space = Space::Point;
    node.mapping = mapping;
    node.inputs.assign({ point });
    node.states = statesOf(mapping->getMechTo());
    return make(std::move(node));
}

NodePtr Graph::pushforward(core::BaseMapping* mapping, const NodePtr& point, const NodePtr& tangent)
{
    if (tangent->isZero())
    {
        return zero(Space::Tangent, statesOf(mapping->getMechTo()));
    }

    const ScaledNode scaledTangent = withItsFactorApart(tangent);

    Node node;
    node.operation = Operation::Pushforward;
    node.space = Space::Tangent;
    node.mapping = mapping;
    node.inputs.assign({ point, scaledTangent.unscaled });
    node.states = statesOf(mapping->getMechTo());
    node.linearization = map(mapping, point);
    return scale(scaledTangent.factor, make(std::move(node)));
}

NodePtr Graph::pullback(core::BaseMapping* mapping, const NodePtr& point, const NodePtr& cotangent)
{
    if (cotangent->isZero())
    {
        return zero(Space::Cotangent, statesOf(mapping->getMechFrom()));
    }

    const ScaledNode scaledCotangent = withItsFactorApart(cotangent);

    Node node;
    node.operation = Operation::Pullback;
    node.space = Space::Cotangent;
    node.mapping = mapping;
    node.inputs.assign({ point, scaledCotangent.unscaled });
    node.states = statesOf(mapping->getMechFrom());
    node.linearization = map(mapping, point);
    return scale(scaledCotangent.factor, make(std::move(node)));
}

NodePtr Graph::pullbackDerivative(core::BaseMapping* mapping, const NodePtr& point, const NodePtr& cotangent,
                                  const NodePtr& tangent)
{
    if (cotangent->isZero() || tangent->isZero())
    {
        return zero(Space::Cotangent, statesOf(mapping->getMechFrom()));
    }

    const ScaledNode scaledCotangent = withItsFactorApart(cotangent);
    const ScaledNode scaledTangent = withItsFactorApart(tangent);

    Node node;
    node.operation = Operation::PullbackDerivative;
    node.space = Space::Cotangent;
    node.mapping = mapping;
    node.inputs.assign({ point, scaledCotangent.unscaled, scaledTangent.unscaled });
    node.states = statesOf(mapping->getMechFrom());
    node.linearization = map(mapping, point);
    return scale(scaledCotangent.factor * scaledTangent.factor, make(std::move(node)));
}


/*****************************************************************************************
 * Calls of a force field and of a mass
 *****************************************************************************************/

NodePtr Graph::value(core::behavior::BaseForceField* forceField, const NodePtr& point, const NodePtr& rate)
{
    Node node;
    node.operation = Operation::Value;
    node.scalarFunction = forceField;
    node.inputs.assign({ point, rate });
    return make(std::move(node));
}

NodePtr Graph::gradient(core::behavior::BaseForceField* forceField, const NodePtr& point, const NodePtr& rate)
{
    Node node;
    node.operation = Operation::Gradient;
    node.space = Space::Cotangent;
    node.scalarFunction = forceField;
    node.inputs.assign({ point, rate });
    node.states = statesOf(forceField);
    return make(std::move(node));
}

NodePtr Graph::gradientDerivative(core::behavior::BaseForceField* forceField, const NodePtr& point, const NodePtr& rate,
                                  const NodePtr& tangent, SReal hessianFactor, SReal rateDerivativeFactor)
{
    if (tangent->isZero() || (hessianFactor == 0 && rateDerivativeFactor == 0))
    {
        return zero(Space::Cotangent, statesOf(forceField));
    }

    const ScaledNode scaledTangent = withItsFactorApart(tangent);

    Node node;
    node.operation = Operation::GradientDerivative;
    node.space = Space::Cotangent;
    node.scalarFunction = forceField;
    node.inputs.assign({ point, rate, scaledTangent.unscaled });
    node.states = statesOf(forceField);
    node.factor = hessianFactor;
    node.secondFactor = rateDerivativeFactor;
    node.linearization = gradient(forceField, point, rate);
    return scale(scaledTangent.factor, make(std::move(node)));
}

NodePtr Graph::metricProduct(core::behavior::BaseMass* mass, const NodePtr& point, const NodePtr& tangent)
{
    if (tangent->isZero())
    {
        return zero(Space::Cotangent, statesOf(mass));
    }

    const ScaledNode scaledTangent = withItsFactorApart(tangent);

    Node node;
    node.operation = Operation::MetricProduct;
    node.space = Space::Cotangent;
    node.metric = mass;
    node.inputs.assign({ point, scaledTangent.unscaled });
    node.states = statesOf(mass);
    return scale(scaledTangent.factor, make(std::move(node)));
}


/*****************************************************************************************
 * Substitution
 *****************************************************************************************/

NodePtr Graph::substitute(const NodePtr& root, const std::map<const Node*, NodePtr>& substitutions)
{
    std::map<const Node*, NodePtr> alreadySubstituted;
    return substituteInto(root, substitutions, alreadySubstituted);
}

NodePtr Graph::substituteInto(const NodePtr& node, const std::map<const Node*, NodePtr>& substitutions,
                              std::map<const Node*, NodePtr>& alreadySubstituted)
{
    const auto replaced = substitutions.find(node.get());
    if (replaced != substitutions.end())
    {
        return replaced->second;
    }

    const auto done = alreadySubstituted.find(node.get());
    if (done != alreadySubstituted.end())
    {
        return done->second;
    }

    type::vector<NodePtr> newInputs;
    for (const auto& input : node->inputs)
    {
        newInputs.push_back(substituteInto(input, substitutions, alreadySubstituted));
    }

    const NodePtr result = newInputs == node->inputs ? node : rebuildWithInputs(*node, newInputs);
    alreadySubstituted[node.get()] = result;
    return result;
}

NodePtr Graph::rebuildWithInputs(const Node& node, const type::vector<NodePtr>& inputs)
{
    switch (node.operation)
    {
        case Operation::Variable:
        case Operation::Zero:
        case Operation::Constant:
            throw std::logic_error("expression: a leaf has no input to substitute");

        case Operation::Join:               return join(inputs);
        case Operation::Sum:                return sum(inputs);
        case Operation::Scale:              return scale(node.factor, inputs[0]);
        case Operation::Retract:            return retract(inputs[0], inputs[1]);
        case Operation::Project:            return project(inputs[0]);
        case Operation::SquaredNorm:        return squaredNorm(inputs[0]);
        case Operation::Dot:                return dot(inputs[0], inputs[1]);
        case Operation::Map:                return map(node.mapping, inputs[0]);
        case Operation::Pushforward:        return pushforward(node.mapping, inputs[0], inputs[1]);
        case Operation::Pullback:           return pullback(node.mapping, inputs[0], inputs[1]);
        case Operation::PullbackDerivative: return pullbackDerivative(node.mapping, inputs[0], inputs[1], inputs[2]);
        case Operation::Value:              return value(node.scalarFunction, inputs[0], inputs[1]);
        case Operation::Gradient:           return gradient(node.scalarFunction, inputs[0], inputs[1]);
        case Operation::GradientDerivative:
            return gradientDerivative(node.scalarFunction, inputs[0], inputs[1], inputs[2], node.factor, node.secondFactor);
        case Operation::MetricProduct:      return metricProduct(node.metric, inputs[0], inputs[1]);
    }
    return nullptr;
}

}  // namespace sofa::simulation::expression
