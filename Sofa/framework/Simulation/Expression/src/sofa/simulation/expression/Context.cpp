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
#include <sofa/simulation/expression/Context.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>
#include <sofa/core/behavior/BaseMechanicalState.h>
#include <sofa/core/behavior/BaseProjectiveConstraintSet.h>
#include <sofa/simulation/MappingGraph.h>

#include <algorithm>
#include <stdexcept>

namespace sofa::simulation::expression
{

namespace
{

template <class ListOfStates>
StateList sortedStates(const ListOfStates& states)
{
    StateList sorted;
    for (auto* state : states)
    {
        sorted.push_back(state);
    }
    std::sort(sorted.begin(), sorted.end());
    sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());
    return sorted;
}

/// The components of the mapping graph the expressions are built from.
type::vector<const core::objectmodel::Base*> componentsOf(const MappingGraph& mappingGraph)
{
    type::vector<const core::objectmodel::Base*> components;

    for (auto* state : mappingGraph.getMainMechanicalStates())
    {
        components.push_back(state);
    }
    mappingGraph.algorithms.traverseTopDown_([&](core::BaseMapping& mapping) { components.push_back(&mapping); });
    mappingGraph.algorithms.traverse_([&](core::behavior::BaseForceField& forceField) { components.push_back(&forceField); });
    mappingGraph.algorithms.traverse_([&](core::behavior::BaseMass& mass) { components.push_back(&mass); });
    mappingGraph.algorithms.traverse_([&](core::behavior::BaseProjectiveConstraintSet& constraint) { components.push_back(&constraint); });

    return components;
}

/// The expression covering the states, built from the expressions on each state.
NodePtr gatherOnStates(Graph& graph, const std::map<const core::BaseState*, NodePtr>& expressionOnState, const StateList& states)
{
    type::vector<NodePtr> pieces;
    for (auto* state : states)
    {
        const auto known = expressionOnState.find(state);
        if (known == expressionOnState.end())
        {
            throw std::logic_error("expression: state '" + state->getName() + "' is not reachable from the root states");
        }

        if (std::find(pieces.begin(), pieces.end(), known->second) == pieces.end())
        {
            pieces.push_back(known->second);
        }
    }
    return graph.join(pieces);
}

/// The cotangents on one of the states, each one once.
type::vector<NodePtr> cotangentsOnStates(const std::map<const core::BaseState*, type::vector<NodePtr>>& cotangentsOnState,
                                         const StateList& states)
{
    type::vector<NodePtr> cotangents;
    for (auto* state : states)
    {
        const auto onState = cotangentsOnState.find(state);
        if (onState == cotangentsOnState.end())
        {
            continue;
        }

        for (const auto& cotangent : onState->second)
        {
            if (std::find(cotangents.begin(), cotangents.end(), cotangent) == cotangents.end())
            {
                cotangents.push_back(cotangent);
            }
        }
    }
    return cotangents;
}

}  // namespace


Context::Context(const MappingGraph& mappingGraph)
    : m_mappingGraph(mappingGraph)
    , m_graph(std::make_shared<Graph>())
{
    if (!mappingGraph.isBuilt())
    {
        throw std::invalid_argument("expression: the mapping graph must be built");
    }

    m_rootStates = sortedStates(mappingGraph.getMainMechanicalStates());
    m_components = componentsOf(mappingGraph);
}

bool Context::isUpToDate() const
{
    return m_mappingGraph.isBuilt() && componentsOf(m_mappingGraph) == m_components;
}


/*****************************************************************************************
 * Variables
 *****************************************************************************************/

Field Context::point(const std::string& name, core::MultiVecCoordId binding)
{
    const NodePtr variable = m_graph->variable(Space::Point, m_rootStates, name);
    m_bindings[variable.get()].positions = binding;
    return { m_graph, variable };
}

Field Context::tangent(const std::string& name, core::MultiVecDerivId binding)
{
    const NodePtr variable = m_graph->variable(Space::Tangent, m_rootStates, name);
    m_bindings[variable.get()].derivatives = binding;
    return { m_graph, variable };
}

Field Context::cotangent(const std::string& name, core::MultiVecDerivId binding)
{
    const NodePtr variable = m_graph->variable(Space::Cotangent, m_rootStates, name);
    m_bindings[variable.get()].derivatives = binding;
    return { m_graph, variable };
}

Field Context::newPoint(const std::string& name)
{
    return { m_graph, m_graph->variable(Space::Point, m_rootStates, name) };
}

Field Context::newTangent(const std::string& name)
{
    return { m_graph, m_graph->variable(Space::Tangent, m_rootStates, name) };
}

Field Context::newCotangent(const std::string& name)
{
    return { m_graph, m_graph->variable(Space::Cotangent, m_rootStates, name) };
}


/*****************************************************************************************
 * The functions of the scene
 *****************************************************************************************/

Scalar Context::potential(const Field& point)
{
    return potential(point, { m_graph, m_graph->zero(Space::Tangent, m_rootStates) });
}

Scalar Context::potential(const Field& point, const Field& rate)
{
    ExpressionOnEachState pointOnState;
    ExpressionOnEachState rateOnState;
    pushforwardToAllStates(point.node(), rate.node(), pointOnState, rateOnState);

    // the sum of the scalar functions, each one at the point and the rate of its states
    type::vector<NodePtr> terms { m_graph->constant(0) };
    m_mappingGraph.algorithms.traverse_([&](core::behavior::BaseForceField& forceField)
    {
        const StateList states = sortedStates(forceField.getMechanicalStates());
        terms.push_back(m_graph->value(&forceField, gatherOnStates(*m_graph, pointOnState, states),
                                       gatherOnStates(*m_graph, rateOnState, states)));
    });

    return { m_graph, m_graph->sum(terms) };
}

LinearOperator Context::metric(const Field& point)
{
    const NodePtr seed = m_graph->freshVariable(Space::Tangent, m_rootStates, "dt");

    ExpressionOnEachState pointOnState;
    ExpressionOnEachState tangentOnState;
    pushforwardToAllStates(point.node(), seed, pointOnState, tangentOnState);

    // the product of each mass with the tangent of its states, pulled back to the root states
    type::vector<NodePtr> products;
    m_mappingGraph.algorithms.traverse_([&](core::behavior::BaseMass& mass)
    {
        const StateList states = sortedStates(mass.getMechanicalStates());
        products.push_back(m_graph->metricProduct(&mass, gatherOnStates(*m_graph, pointOnState, states),
                                                  gatherOnStates(*m_graph, tangentOnState, states)));
    });

    return { m_graph, seed, pullbackToTheRootStates(pointOnState, products) };
}

Field Context::project(const Field& field)
{
    return { m_graph, m_graph->project(field.node()) };
}


/*****************************************************************************************
 * Through the mappings
 *****************************************************************************************/

void Context::pushforwardToAllStates(const NodePtr& point, const NodePtr& tangent,
                                     ExpressionOnEachState& pointOnState, ExpressionOnEachState& tangentOnState)
{
    for (auto* state : m_rootStates)
    {
        pointOnState[state] = point;
        tangentOnState[state] = tangent;
    }

    // from the root states to the leaves: y = phi(x), t_y = J(x) t
    m_mappingGraph.algorithms.traverseTopDown_([&](core::BaseMapping& mapping)
    {
        if (!mapping.isMechanical())
        {
            return;
        }

        const StateList parentStates = sortedStates(mapping.getMechFrom());
        const NodePtr parentPoint = gatherOnStates(*m_graph, pointOnState, parentStates);
        const NodePtr parentTangent = gatherOnStates(*m_graph, tangentOnState, parentStates);

        const NodePtr childPoint = m_graph->map(&mapping, parentPoint);
        const NodePtr childTangent = m_graph->pushforward(&mapping, parentPoint, parentTangent);
        for (auto* childState : mapping.getMechTo())
        {
            pointOnState[childState] = childPoint;
            tangentOnState[childState] = childTangent;
        }
    });
}

NodePtr Context::pullbackToTheRootStates(const ExpressionOnEachState& pointOnState, const type::vector<NodePtr>& cotangents)
{
    // the cotangents known on each state (a cotangent may cover several states)
    std::map<const core::BaseState*, type::vector<NodePtr>> cotangentsOnState;
    for (const auto& cotangent : cotangents)
    {
        for (auto* state : cotangent->states)
        {
            cotangentsOnState[state].push_back(cotangent);
        }
    }

    // from the leaves to the root states: each mapping pulls back the sum of the cotangents on its child states
    m_mappingGraph.algorithms.traverseBottomUp_([&](core::BaseMapping& mapping)
    {
        if (!mapping.isMechanical())
        {
            return;
        }

        const type::vector<NodePtr> onChildStates = cotangentsOnStates(cotangentsOnState, sortedStates(mapping.getMechTo()));
        if (onChildStates.empty())
        {
            return;
        }

        const NodePtr parentPoint = gatherOnStates(*m_graph, pointOnState, sortedStates(mapping.getMechFrom()));
        const NodePtr pulledBack = m_graph->pullback(&mapping, parentPoint, m_graph->sum(onChildStates));
        for (auto* state : pulledBack->states)
        {
            cotangentsOnState[state].push_back(pulledBack);
        }
    });

    type::vector<NodePtr> onRootStates = cotangentsOnStates(cotangentsOnState, m_rootStates);
    onRootStates.push_back(m_graph->zero(Space::Cotangent, m_rootStates)); // covers all the root states
    return m_graph->sum(onRootStates);
}

}  // namespace sofa::simulation::expression
