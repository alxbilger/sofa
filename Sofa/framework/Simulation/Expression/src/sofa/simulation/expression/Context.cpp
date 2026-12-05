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
StateList sortUnique(StateList states)
{
    std::sort(states.begin(), states.end());
    states.erase(std::unique(states.begin(), states.end()), states.end());
    return states;
}

/// The components of the mapping graph the expressions are built from.
type::vector<const core::objectmodel::Base*> componentsOf(const MappingGraph& graph)
{
    type::vector<const core::objectmodel::Base*> components;
    for (auto* state : graph.getMainMechanicalStates()) components.push_back(state);
    graph.algorithms.traverseTopDown_([&](core::BaseMapping& mapping) { components.push_back(&mapping); });
    graph.algorithms.traverse_([&](core::behavior::BaseForceField& psi) { components.push_back(&psi); });
    graph.algorithms.traverse_([&](core::behavior::BaseMass& mu) { components.push_back(&mu); });
    graph.algorithms.traverse_([&](core::behavior::BaseProjectiveConstraintSet& c) { components.push_back(&c); });
    return components;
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
    for (auto* state : mappingGraph.getMainMechanicalStates())
    {
        m_rootStates.push_back(state);
    }
    m_rootStates = sortUnique(m_rootStates);
    m_components = componentsOf(mappingGraph);
}

bool Context::isUpToDate() const
{
    return m_mappingGraph.isBuilt() && componentsOf(m_mappingGraph) == m_components;
}

Field Context::point(const std::string& name, core::MultiVecCoordId binding)
{
    auto node = m_graph->variable(Space::Point, m_rootStates, name);
    m_bindings[node.get()].point = binding;
    return { m_graph, node };
}

Field Context::tangent(const std::string& name, core::MultiVecDerivId binding)
{
    auto node = m_graph->variable(Space::Tangent, m_rootStates, name);
    m_bindings[node.get()].deriv = binding;
    return { m_graph, node };
}

Field Context::cotangent(const std::string& name, core::MultiVecDerivId binding)
{
    auto node = m_graph->variable(Space::Cotangent, m_rootStates, name);
    m_bindings[node.get()].deriv = binding;
    return { m_graph, node };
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

Field Context::project(const Field& f)
{
    return { m_graph, m_graph->project(f.node()) };
}

Scalar Context::potential(const Field& x)
{
    return potential(x, { m_graph, m_graph->zero(Space::Tangent, m_rootStates) });
}

namespace
{
/// Expression covering @p states, built from the expressions known per state.
NodePtr gather(Graph& g, const std::map<const core::BaseState*, NodePtr>& perState, const StateList& states)
{
    type::vector<NodePtr> pieces;
    for (auto* s : states)
    {
        const auto it = perState.find(s);
        if (it == perState.end())
        {
            throw std::logic_error("expression: state '" + s->getName() + "' is not reachable from the root states");
        }
        if (std::find(pieces.begin(), pieces.end(), it->second) == pieces.end())
        {
            pieces.push_back(it->second);
        }
    }
    return g.join(pieces);
}
}  // namespace

void Context::pushforwardToAllStates(const Field& x, const NodePtr& t, PerState& pointOf, PerState& tangentOf)
{
    auto& g = *m_graph;
    for (auto* s : m_rootStates)
    {
        pointOf[s] = x.node();
        tangentOf[s] = t;
    }

    // top-down order of the mapping graph
    m_mappingGraph.algorithms.traverseTopDown_([&](core::BaseMapping& mapping)
    {
        if (!mapping.isMechanical()) return;

        StateList from;
        for (auto* s : mapping.getMechFrom()) from.push_back(s);
        from = sortUnique(from);
        const auto xIn = gather(g, pointOf, from);
        const auto tIn = gather(g, tangentOf, from);

        const auto y = g.map(&mapping, xIn);
        const auto ty = g.pushforward(&mapping, xIn, tIn);
        for (auto* s : mapping.getMechTo())
        {
            pointOf[s] = y;
            tangentOf[s] = ty;
        }
    });
}

NodePtr Context::pullbackToRoot(const PerState& pointOf, const type::vector<NodePtr>& contributions)
{
    auto& g = *m_graph;

    // cotangent contributions known per state (a contribution may span several states)
    std::map<const core::BaseState*, type::vector<NodePtr>> contributionsOf;
    auto add = [&](const NodePtr& c)
    {
        for (auto* s : c->states) contributionsOf[s].push_back(c);
    };
    for (const auto& c : contributions) add(c);

    auto distinctOn = [&](const StateList& states)
    {
        type::vector<NodePtr> distinct;
        for (auto* s : states)
        {
            for (const auto& c : contributionsOf[s])
            {
                if (std::find(distinct.begin(), distinct.end(), c) == distinct.end()) distinct.push_back(c);
            }
        }
        return distinct;
    };

    // bottom-up order of the mapping graph: J^T of each mapping
    m_mappingGraph.algorithms.traverseBottomUp_([&](core::BaseMapping& mapping)
    {
        if (!mapping.isMechanical()) return;

        StateList from, to;
        for (auto* s : mapping.getMechFrom()) from.push_back(s);
        for (auto* s : mapping.getMechTo()) to.push_back(s);
        from = sortUnique(from);
        to = sortUnique(to);

        const auto onChild = distinctOn(to);
        if (onChild.empty()) return;

        // each Pullback reads only the "to" states of its mapping
        add(g.pullback(&mapping, gather(g, pointOf, from), g.sum(onChild)));
    });

    auto onRoot = distinctOn(m_rootStates);
    onRoot.push_back(g.zero(Space::Cotangent, m_rootStates));
    return g.sum(onRoot);
}

LinearOperator Context::metric(const Field& x)
{
    auto& g = *m_graph;
    const auto seed = g.freshVariable(Space::Tangent, m_rootStates, "dt");

    PerState pointOf, tangentOf;
    pushforwardToAllStates(x, seed, pointOf, tangentOf);

    type::vector<NodePtr> contributions;
    m_mappingGraph.algorithms.traverse_([&](core::behavior::BaseMass& mu)
    {
        StateList states;
        for (auto* s : mu.getMechanicalStates()) states.push_back(s);
        states = sortUnique(states);
        contributions.push_back(g.metricProduct(&mu, gather(g, pointOf, states), gather(g, tangentOf, states)));
    });

    return { m_graph, seed, pullbackToRoot(pointOf, contributions) };
}

Scalar Context::potential(const Field& x, const Field& r)
{
    auto& g = *m_graph;

    PerState pointOf, rateOf;
    pushforwardToAllStates(x, r.node(), pointOf, rateOf);

    // sum of the scalar functions
    type::vector<NodePtr> terms { g.constant(0) };
    m_mappingGraph.algorithms.traverse_([&](core::behavior::BaseForceField& psi)
    {
        StateList states;
        for (auto* s : psi.getMechanicalStates()) states.push_back(s);
        states = sortUnique(states);
        terms.push_back(g.value(&psi, gather(g, pointOf, states), gather(g, rateOf, states)));
    });

    return { m_graph, g.sum(terms) };
}

}  // namespace sofa::simulation::expression
