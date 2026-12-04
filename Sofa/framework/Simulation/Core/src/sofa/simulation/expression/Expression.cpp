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
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace sofa::simulation::expression
{

const char* toString(Op op)
{
    switch (op)
    {
        case Op::Variable: return "Variable";
        case Op::Zero: return "Zero";
        case Op::Constant: return "Constant";
        case Op::Join: return "Join";
        case Op::Sum: return "Sum";
        case Op::Scale: return "Scale";
        case Op::Retract: return "Retract";
        case Op::Project: return "Project";
        case Op::Map: return "Map";
        case Op::Pushforward: return "Pushforward";
        case Op::Pullback: return "Pullback";
        case Op::PreparePullbackDerivative: return "PreparePullbackDerivative";
        case Op::PullbackDerivative: return "PullbackDerivative";
        case Op::Value: return "Value";
        case Op::Gradient: return "Gradient";
        case Op::GradientDerivative: return "GradientDerivative";
        case Op::MetricProduct: return "MetricProduct";
    }
    return "?";
}

const char* toString(Space space)
{
    switch (space)
    {
        case Space::None: return "none";
        case Space::Scalar: return "scalar";
        case Space::Point: return "point";
        case Space::Tangent: return "tangent";
        case Space::Cotangent: return "cotangent";
    }
    return "?";
}

namespace
{

StateList sorted(StateList states)
{
    std::sort(states.begin(), states.end());
    states.erase(std::unique(states.begin(), states.end()), states.end());
    return states;
}

StateList statesOf(const type::vector<core::behavior::BaseMechanicalState*>& states)
{
    return sorted(states);
}

StateList statesOf(core::behavior::StateAccessor* component)
{
    StateList states;
    for (auto* mstate : component->getMechanicalStates())
    {
        states.push_back(mstate);
    }
    return sorted(states);
}

/// Split a node into (factor, unscaled node).
std::pair<SReal, NodePtr> splitScale(const NodePtr& n)
{
    if (n && n->op == Op::Scale)
    {
        return {n->factor, n->inputs[0]};
    }
    return {1, n};
}

bool isZero(const NodePtr& n)
{
    return n == nullptr || n->isZero() || (n->op == Op::Constant && n->factor == 0);
}

}  // namespace

StateList unionOf(const StateList& a, const StateList& b)
{
    StateList result;
    std::set_union(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(result));
    return result;
}

std::string Node::label() const
{
    std::ostringstream oss;
    oss << expression::toString(op);
    if (mapping)
    {
        oss << "[" << mapping->getName() << "]";
    }
    if (scalarFunction)
    {
        oss << "[" << scalarFunction->getName() << "]";
    }
    if (metric)
    {
        oss << "[" << metric->getName() << "]";
    }
    if (op == Op::Variable)
    {
        oss << "<" << name << ">";
    }
    if (op == Op::Constant || op == Op::Scale)
    {
        oss << "<" << factor << ">";
    }
    if (op == Op::GradientDerivative)
    {
        oss << "<a=" << factor << ",b=" << factor2 << ">";
    }
    return oss.str();
}

/*****************************************************************************************
 * Graph
 *****************************************************************************************/

NodePtr Graph::make(Node&& proto)
{
    std::vector<const Node*> inputs;
    inputs.reserve(proto.inputs.size());
    for (const auto& in : proto.inputs)
    {
        inputs.push_back(in.get());
    }
    std::vector<const void*> states(proto.states.begin(), proto.states.end());

    Key key { proto.op, proto.space, proto.mapping, proto.scalarFunction, proto.metric,
              std::move(inputs), std::move(states), proto.factor, proto.factor2, proto.name };

    if (const auto it = m_nodes.find(key); it != m_nodes.end())
    {
        return it->second;
    }
    proto.id = m_nodes.size();
    auto node = std::make_shared<const Node>(std::move(proto));
    m_nodes.emplace(std::move(key), node);
    return node;
}

std::unordered_map<const Node*, Graph::Usage> Graph::usage() const
{
    // references held by the nodes of the graph
    std::unordered_map<const Node*, long> internalReferences;
    for (const auto& [key, node] : m_nodes)
    {
        for (const auto& input : node->inputs) ++internalReferences[input.get()];
        if (node->linearization) ++internalReferences[node->linearization.get()];
    }

    // nodes in use: referred to from outside the graph (the table holds one reference), and
    // everything they refer to
    std::unordered_set<const Node*> inUse;
    std::vector<const Node*> stack;
    for (const auto& [key, node] : m_nodes)
    {
        if (node.use_count() - 1 > internalReferences[node.get()]) stack.push_back(node.get());
    }
    while (!stack.empty())
    {
        const Node* n = stack.back();
        stack.pop_back();
        if (!inUse.insert(n).second) continue;
        for (const auto& input : n->inputs) stack.push_back(input.get());
        if (n->linearization) stack.push_back(n->linearization.get());
    }

    std::unordered_map<const Node*, Usage> usage;
    for (const Node* n : inUse)
    {
        for (const auto& input : n->inputs)
        {
            auto& u = usage[input.get()];
            ++u.nbConsumers;
            u.consumer = n;
        }
    }
    return usage;
}

NodePtr Graph::variable(Space space, const StateList& states, const std::string& name)
{
    Node n;
    n.op = Op::Variable;
    n.space = space;
    n.states = sorted(states);
    n.name = name;
    return make(std::move(n));
}

NodePtr Graph::freshVariable(Space space, const StateList& states, const std::string& prefix)
{
    return variable(space, states, prefix + "#" + std::to_string(m_variableCounter++));
}

NodePtr Graph::zero(Space space, const StateList& states)
{
    if (space == Space::Scalar)
    {
        return constant(0);
    }
    Node n;
    n.op = Op::Zero;
    n.space = space;
    n.states = sorted(states);
    return make(std::move(n));
}

NodePtr Graph::constant(SReal value)
{
    Node n;
    n.op = Op::Constant;
    n.space = Space::Scalar;
    n.factor = value;
    return make(std::move(n));
}

NodePtr Graph::join(const type::vector<NodePtr>& pieces)
{
    if (pieces.empty())
    {
        throw std::invalid_argument("expression: join of no piece");
    }
    if (pieces.size() == 1)
    {
        return pieces.front();
    }

    Node n;
    n.op = Op::Join;
    n.space = pieces.front()->space;
    for (const auto& p : pieces)
    {
        if (p->space != n.space)
        {
            throw std::invalid_argument("expression: join of fields of different spaces");
        }
        const auto merged = unionOf(n.states, p->states);
        if (merged.size() != n.states.size() + p->states.size())
        {
            throw std::invalid_argument("expression: join of overlapping fields (use sum instead)");
        }
        n.states = merged;
    }
    n.inputs = pieces;
    std::sort(n.inputs.begin(), n.inputs.end(), [](const NodePtr& a, const NodePtr& b){ return a->id < b->id; });
    return make(std::move(n));
}

NodePtr Graph::sum(const type::vector<NodePtr>& terms)
{
    // 1. flatten nested sums, compute the domain
    type::vector<NodePtr> flat;
    Space space = Space::None;
    StateList domain;
    std::function<void(const NodePtr&)> flatten = [&](const NodePtr& t)
    {
        if (!t) return;
        if (space == Space::None) space = t->space;
        else if (space != t->space)
            throw std::invalid_argument("expression: sum of expressions of different spaces");

        domain = unionOf(domain, t->states);
        if (t->op == Op::Sum)
        {
            for (const auto& in : t->inputs) flatten(in);
        }
        else
        {
            flat.push_back(t);
        }
    };
    for (const auto& t : terms) flatten(t);

    if (space == Space::None)
    {
        throw std::invalid_argument("expression: sum of no term");
    }

    // 2. drop zeros, fold scalar constants
    type::vector<NodePtr> nonZero;
    SReal constantSum = 0;
    for (const auto& t : flat)
    {
        if (isZero(t)) continue;
        if (t->op == Op::Constant) { constantSum += t->factor; continue; }
        nonZero.push_back(t);
    }
    if (space == Space::Scalar && constantSum != 0)
    {
        nonZero.push_back(constant(constantSum));
    }
    if (nonZero.empty())
    {
        return zero(space, domain);
    }

    // 3. factor out a common scale: a*u + a*v = a*(u + v)
    if (nonZero.size() > 1)
    {
        const SReal common = splitScale(nonZero.front()).first;
        const bool allSame = common != 1 && std::all_of(nonZero.begin(), nonZero.end(),
            [common](const NodePtr& t){ return t->op == Op::Scale && t->factor == common; });
        if (allSame)
        {
            type::vector<NodePtr> inner;
            for (const auto& t : nonZero) inner.push_back(t->inputs[0]);
            // pad the domain so that the inner sum covers the same states
            inner.push_back(zero(space, domain));
            return scale(common, sum(inner));
        }
    }

    // 4. keep the domain: states not covered by any nonzero term are explicitly zero
    StateList covered;
    for (const auto& t : nonZero) covered = unionOf(covered, t->states);
    if (covered.size() != domain.size())
    {
        StateList missing;
        std::set_difference(domain.begin(), domain.end(), covered.begin(), covered.end(), std::back_inserter(missing));
        nonZero.push_back(zero(space, missing));
    }

    if (nonZero.size() == 1)
    {
        return nonZero.front();
    }

    Node n;
    n.op = Op::Sum;
    n.space = space;
    n.states = domain;
    n.inputs = nonZero;
    std::sort(n.inputs.begin(), n.inputs.end(), [](const NodePtr& a, const NodePtr& b){ return a->id < b->id; });
    return make(std::move(n));
}

NodePtr Graph::scale(SReal factor, const NodePtr& input)
{
    if (factor == 1 || isZero(input))
    {
        return input;
    }
    if (factor == 0)
    {
        return zero(input->space, input->states);
    }
    if (input->op == Op::Constant)
    {
        return constant(factor * input->factor);
    }
    if (input->op == Op::Scale)
    {
        return scale(factor * input->factor, input->inputs[0]);
    }
    Node n;
    n.op = Op::Scale;
    n.space = input->space;
    n.states = input->states;
    n.inputs = decltype(n.inputs){ input };
    n.factor = factor;
    return make(std::move(n));
}

NodePtr Graph::retract(const NodePtr& x, const NodePtr& t)
{
    if (isZero(t))
    {
        return x;
    }
    if (x->space != Space::Point || t->space != Space::Tangent)
    {
        throw std::invalid_argument("expression: retract expects a point and a tangent");
    }
    Node n;
    n.op = Op::Retract;
    n.space = Space::Point;
    n.inputs = decltype(n.inputs){ x, t };
    n.states = x->states;
    return make(std::move(n));
}

NodePtr Graph::project(const NodePtr& input)
{
    if (isZero(input) || input->op == Op::Project)
    {
        return input; // P 0 = 0, P P = P
    }
    const auto [a, u] = splitScale(input);
    Node n;
    n.op = Op::Project;
    n.space = u->space;
    n.inputs = decltype(n.inputs){ u };
    n.states = u->states;
    return scale(a, make(std::move(n)));
}

NodePtr Graph::map(core::BaseMapping* mapping, const NodePtr& x)
{
    Node n;
    n.op = Op::Map;
    n.space = Space::Point;
    n.mapping = mapping;
    n.inputs = decltype(n.inputs){ x };
    n.states = statesOf(mapping->getMechTo());
    return make(std::move(n));
}

NodePtr Graph::pushforward(core::BaseMapping* mapping, const NodePtr& x, const NodePtr& t)
{
    const auto to = statesOf(mapping->getMechTo());
    if (isZero(t))
    {
        return zero(Space::Tangent, to);
    }
    const auto [a, tu] = splitScale(t);
    Node n;
    n.op = Op::Pushforward;
    n.space = Space::Tangent;
    n.mapping = mapping;
    n.inputs = decltype(n.inputs){ x, tu };
    n.states = to;
    n.linearization = map(mapping, x);
    return scale(a, make(std::move(n)));
}

NodePtr Graph::pullback(core::BaseMapping* mapping, const NodePtr& x, const NodePtr& c)
{
    const auto from = statesOf(mapping->getMechFrom());
    if (isZero(c))
    {
        return zero(Space::Cotangent, from);
    }
    const auto [a, cu] = splitScale(c);
    Node n;
    n.op = Op::Pullback;
    n.space = Space::Cotangent;
    n.mapping = mapping;
    n.inputs = decltype(n.inputs){ x, cu };
    n.states = from;
    n.linearization = map(mapping, x);
    return scale(a, make(std::move(n)));
}

NodePtr Graph::preparePullbackDerivative(core::BaseMapping* mapping, const NodePtr& x, const NodePtr& c)
{
    Node n;
    n.op = Op::PreparePullbackDerivative;
    n.space = Space::None;
    n.mapping = mapping;
    n.inputs = decltype(n.inputs){ x, c };
    n.linearization = map(mapping, x);
    return make(std::move(n));
}

NodePtr Graph::pullbackDerivative(core::BaseMapping* mapping, const NodePtr& x, const NodePtr& c, const NodePtr& t)
{
    const auto from = statesOf(mapping->getMechFrom());
    if (isZero(c) || isZero(t))
    {
        return zero(Space::Cotangent, from);
    }
    const auto [a, cu] = splitScale(c);
    const auto [b, tu] = splitScale(t);
    Node n;
    n.op = Op::PullbackDerivative;
    n.space = Space::Cotangent;
    n.mapping = mapping;
    n.inputs = decltype(n.inputs){ x, cu, tu };
    n.states = from;
    n.linearization = preparePullbackDerivative(mapping, x, cu);
    return scale(a * b, make(std::move(n)));
}

NodePtr Graph::value(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r)
{
    Node n;
    n.op = Op::Value;
    n.space = Space::Scalar;
    n.scalarFunction = psi;
    n.inputs = decltype(n.inputs){ y, r };
    return make(std::move(n));
}

NodePtr Graph::gradient(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r)
{
    Node n;
    n.op = Op::Gradient;
    n.space = Space::Cotangent;
    n.scalarFunction = psi;
    n.inputs = decltype(n.inputs){ y, r };
    n.states = statesOf(psi);
    return make(std::move(n));
}

NodePtr Graph::gradientDerivative(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r,
                                  const NodePtr& t, SReal a, SReal b)
{
    const auto states = statesOf(psi);
    if (isZero(t) || (a == 0 && b == 0))
    {
        return zero(Space::Cotangent, states);
    }
    const auto [s, tu] = splitScale(t);
    Node n;
    n.op = Op::GradientDerivative;
    n.space = Space::Cotangent;
    n.scalarFunction = psi;
    n.inputs = decltype(n.inputs){ y, r, tu };
    n.states = states;
    n.factor = a;
    n.factor2 = b;
    n.linearization = gradient(psi, y, r);
    return scale(s, make(std::move(n)));
}

NodePtr Graph::metricProduct(core::behavior::BaseMass* mu, const NodePtr& y, const NodePtr& t)
{
    const auto states = statesOf(mu);
    if (isZero(t))
    {
        return zero(Space::Cotangent, states);
    }
    const auto [s, tu] = splitScale(t);
    Node n;
    n.op = Op::MetricProduct;
    n.space = Space::Cotangent;
    n.metric = mu;
    n.inputs = decltype(n.inputs){ y, tu };
    n.states = states;
    return scale(s, make(std::move(n)));
}

NodePtr Graph::substitute(const NodePtr& root, const std::map<const Node*, NodePtr>& substitutions)
{
    std::unordered_map<const Node*, NodePtr> memo;
    std::function<NodePtr(const NodePtr&)> rec = [&](const NodePtr& n) -> NodePtr
    {
        if (!n) return n;
        if (const auto it = substitutions.find(n.get()); it != substitutions.end()) return it->second;
        if (const auto it = memo.find(n.get()); it != memo.end()) return it->second;

        type::vector<NodePtr> in;
        bool changed = false;
        for (const auto& i : n->inputs)
        {
            in.push_back(rec(i));
            changed |= in.back() != i;
        }

        NodePtr result = n;
        if (changed)
        {
            switch (n->op)
            {
                case Op::Variable: case Op::Zero: case Op::Constant: break;
                case Op::Join: result = join(in); break;
                case Op::Sum: result = sum(in); break;
                case Op::Scale: result = scale(n->factor, in[0]); break;
                case Op::Retract: result = retract(in[0], in[1]); break;
                case Op::Project: result = project(in[0]); break;
                case Op::Map: result = map(n->mapping, in[0]); break;
                case Op::Pushforward: result = pushforward(n->mapping, in[0], in[1]); break;
                case Op::Pullback: result = pullback(n->mapping, in[0], in[1]); break;
                case Op::PreparePullbackDerivative: result = preparePullbackDerivative(n->mapping, in[0], in[1]); break;
                case Op::PullbackDerivative: result = pullbackDerivative(n->mapping, in[0], in[1], in[2]); break;
                case Op::Value: result = value(n->scalarFunction, in[0], in[1]); break;
                case Op::Gradient: result = gradient(n->scalarFunction, in[0], in[1]); break;
                case Op::GradientDerivative: result = gradientDerivative(n->scalarFunction, in[0], in[1], in[2], n->factor, n->factor2); break;
                case Op::MetricProduct: result = metricProduct(n->metric, in[0], in[1]); break;
            }
        }
        memo[n.get()] = result;
        return result;
    };
    return rec(root);
}

/*****************************************************************************************
 * Traversal and printing
 *****************************************************************************************/

type::vector<const Node*> topologicalOrder(const type::vector<NodePtr>& roots, bool followLinearizations)
{
    type::vector<const Node*> order;
    std::unordered_set<const Node*> visited;
    std::function<void(const Node*)> visit = [&](const Node* n)
    {
        if (!n || !visited.insert(n).second) return;
        for (const auto& in : n->inputs) visit(in.get());
        if (followLinearizations) visit(n->linearization.get());
        order.push_back(n);
    };
    for (const auto& r : roots) visit(r.get());
    return order;
}

std::string toString(const type::vector<NodePtr>& roots)
{
    const auto order = topologicalOrder(roots, true);
    std::unordered_map<const Node*, std::size_t> index;
    std::ostringstream oss;
    for (const Node* n : order)
    {
        const auto i = index.size();
        index[n] = i;
        oss << "%" << i << " = " << n->label() << "(";
        for (std::size_t k = 0; k < n->inputs.size(); ++k)
        {
            oss << (k ? ", " : "") << "%" << index.at(n->inputs[k].get());
        }
        oss << ") : " << toString(n->space);
        if (!n->states.empty())
        {
            oss << " on {";
            for (std::size_t k = 0; k < n->states.size(); ++k)
            {
                oss << (k ? ", " : "") << n->states[k]->getName();
            }
            oss << "}";
        }
        if (n->linearization)
        {
            oss << "  after %" << index.at(n->linearization.get());
        }
        oss << "\n";
    }
    return oss.str();
}

/*****************************************************************************************
 * Handles
 *****************************************************************************************/

namespace
{
const std::shared_ptr<Graph>& sameGraph(const std::shared_ptr<Graph>& a, const std::shared_ptr<Graph>& b)
{
    if (a != b && a && b)
    {
        throw std::invalid_argument("expression: expressions from different graphs");
    }
    return a ? a : b;
}
}

Scalar operator+(const Scalar& a, const Scalar& b)
{
    const auto& g = sameGraph(a.graph(), b.graph());
    return { g, g->sum(a.node(), b.node()) };
}

Scalar operator*(SReal a, const Scalar& s)
{
    return { s.graph(), s.graph()->scale(a, s.node()) };
}

Field operator+(const Field& a, const Field& b)
{
    const auto& g = sameGraph(a.graph(), b.graph());
    return { g, g->sum(a.node(), b.node()) };
}

Field operator-(const Field& a, const Field& b)
{
    return a + (-1 * b);
}

Field operator-(const Field& a)
{
    return -1 * a;
}

Field operator*(SReal a, const Field& f)
{
    return { f.graph(), f.graph()->scale(a, f.node()) };
}

Field retract(const Field& x, const Field& t)
{
    const auto& g = sameGraph(x.graph(), t.graph());
    return { g, g->retract(x.node(), t.node()) };
}

Field substitute(const Field& expr, const Field& variable, const Field& value)
{
    const auto& g = sameGraph(expr.graph(), value.graph());
    return { g, g->substitute(expr.node(), {{variable.node().get(), value.node()}}) };
}

Scalar substitute(const Scalar& expr, const Field& variable, const Field& value)
{
    const auto& g = sameGraph(expr.graph(), value.graph());
    return { g, g->substitute(expr.node(), {{variable.node().get(), value.node()}}) };
}

LinOp substitute(const LinOp& op, const Field& variable, const Field& value)
{
    if (op.isZero()) return op;
    const auto& g = sameGraph(op.graph(), value.graph());
    return { g, op.seed(), g->substitute(op.output(), {{variable.node().get(), value.node()}}) };
}

Field LinOp::operator()(const Field& t) const
{
    if (isZero())
    {
        return { m_graph, m_graph->zero(Space::Cotangent, m_output ? m_output->states : StateList{}) };
    }
    return { m_graph, m_graph->substitute(m_output, {{m_seed.get(), t.node()}}) };
}

std::string LinOp::toString() const
{
    std::ostringstream oss;
    oss << "LinOp: " << (m_seed ? m_seed->name : "?") << " -> output (last line)\n";
    if (m_output)
    {
        oss << expression::toString({m_output});
    }
    else
    {
        oss << "  zero\n";
    }
    return oss.str();
}

LinOp operator+(const LinOp& a, const LinOp& b)
{
    if (a.isZero()) return b;
    if (b.isZero()) return a;
    const auto& g = sameGraph(a.graph(), b.graph());
    const auto seed = g->freshVariable(Space::Tangent, unionOf(a.seed()->states, b.seed()->states), "seed");
    const auto oa = g->substitute(a.output(), {{a.seed().get(), seed}});
    const auto ob = g->substitute(b.output(), {{b.seed().get(), seed}});
    return { g, seed, g->sum(oa, ob) };
}

LinOp operator-(const LinOp& a, const LinOp& b)
{
    return a + (-1 * b);
}

LinOp operator-(const LinOp& a)
{
    return -1 * a;
}

LinOp operator*(SReal a, const LinOp& op)
{
    if (op.isZero()) return op;
    return { op.graph(), op.seed(), op.graph()->scale(a, op.output()) };
}

}  // namespace sofa::simulation::expression
