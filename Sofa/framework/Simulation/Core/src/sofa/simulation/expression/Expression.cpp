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
        case Op::SquaredNorm: return "SquaredNorm";
        case Op::Dot: return "Dot";
        case Op::Map: return "Map";
        case Op::Pushforward: return "Pushforward";
        case Op::Pullback: return "Pullback";
        case Op::PullbackDerivative: return "PullbackDerivative";
        case Op::Value: return "Value";
        case Op::Gradient: return "Gradient";
        case Op::GradientDerivative: return "GradientDerivative";
        case Op::MetricProduct: return "MetricProduct";
    }
    return "?";
}

std::string Node::label() const
{
    std::string s = toString(op);
    if (mapping) s += "[" + mapping->getName() + "]";
    if (scalarFunction) s += "[" + scalarFunction->getName() + "]";
    if (metric) s += "[" + metric->getName() + "]";
    if (op == Op::Variable) s += "<" + name + ">";
    return s;
}

namespace
{

StateList sorted(StateList states)
{
    std::sort(states.begin(), states.end());
    states.erase(std::unique(states.begin(), states.end()), states.end());
    return states;
}

StateList statesOf(core::behavior::StateAccessor* component)
{
    StateList states;
    for (auto* s : component->getMechanicalStates()) states.push_back(s);
    return sorted(states);
}

StateList statesOf(const type::vector<core::behavior::BaseMechanicalState*>& states)
{
    return sorted(states);
}

/// u = factor * unscaled
std::pair<SReal, NodePtr> splitScale(const NodePtr& u)
{
    if (u->op == Op::Scale) return { u->factor, u->inputs[0] };
    return { 1, u };
}

}  // namespace

StateList unionOf(const StateList& a, const StateList& b)
{
    StateList result;
    std::set_union(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(result));
    return result;
}

/*****************************************************************************************
 * Graph
 *****************************************************************************************/

NodePtr Graph::make(Node&& node)
{
    Key key { node.op, node.space, nullptr, {}, node.states, node.factor, node.factor2, node.name };
    key.component = node.mapping ? static_cast<const void*>(node.mapping)
                  : node.scalarFunction ? static_cast<const void*>(node.scalarFunction)
                                        : static_cast<const void*>(node.metric);
    for (const auto& in : node.inputs) key.inputs.push_back(in.get());

    if (const auto it = m_nodes.find(key); it != m_nodes.end()) return it->second;

    node.id = m_nodes.size();
    auto result = std::make_shared<const Node>(std::move(node));
    m_nodes.emplace(std::move(key), result);
    return result;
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
    return variable(space, states, prefix + "#" + std::to_string(m_nbFreshVariables++));
}

NodePtr Graph::zero(Space space, const StateList& states)
{
    if (space == Space::Scalar) return constant(0);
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
    n.factor = value;
    return make(std::move(n));
}

NodePtr Graph::join(const type::vector<NodePtr>& pieces)
{
    if (pieces.size() == 1) return pieces.front();

    Node n;
    n.op = Op::Join;
    n.space = pieces.at(0)->space;
    for (const auto& p : pieces)
    {
        const auto states = unionOf(n.states, p->states);
        if (p->space != n.space || states.size() != n.states.size() + p->states.size())
        {
            throw std::invalid_argument("expression: join of fields of different spaces, or on the same states");
        }
        n.states = states;
    }
    n.inputs = pieces;
    std::sort(n.inputs.begin(), n.inputs.end(), [](const NodePtr& a, const NodePtr& b) { return a->id < b->id; });
    return make(std::move(n));
}

/**
 * Collects the terms of a sum which differ only by their factors:
 * - a n + b n = (a + b) n;
 * - a GD<a1,b1>(t) + b GD<a2,b2>(t) = GD<a a1 + b a2, a b1 + b b2>(t), for the same scalar function
 *   at the same point: one call of addDForce, with a kFactor and a bFactor.
 * A nested sum is expanded only if it has such a term in common with the other terms. Otherwise it
 * is kept, so that it is computed once if it is shared.
 */
type::vector<NodePtr> Graph::collectLikeTerms(const type::vector<NodePtr>& terms)
{
    struct Term
    {
        SReal coef;
        NodePtr node;
    };
    // the terms which can be collected have the same kind
    using Kind = std::pair<const Node*, const Node*>;
    const auto kindOf = [](const NodePtr& n) -> Kind
    {
        if (n->op == Op::GradientDerivative) return { n->linearization.get(), n->inputs[2].get() };
        return { n.get(), nullptr };
    };

    type::vector<Term> flat;
    for (const auto& t : terms)
    {
        const auto [coef, node] = splitScale(t);
        flat.push_back({ coef, node });
    }

    // the kinds of the terms of a term, through its nested sums
    std::function<void(const NodePtr&, std::set<Kind>&)> kindsIn = [&](const NodePtr& n, std::set<Kind>& kinds)
    {
        const NodePtr& u = splitScale(n).second;
        if (u->isZero()) return;
        if (u->op != Op::Sum) kinds.insert(kindOf(u));
        else for (const auto& i : u->inputs) kindsIn(i, kinds);
    };

    // expand the nested sums having a term in common with another term
    for (bool expanded = true; expanded;)
    {
        expanded = false;
        type::vector<std::set<Kind>> kinds(flat.size());
        std::map<Kind, int> count; // number of terms containing each kind
        for (std::size_t k = 0; k < flat.size(); ++k)
        {
            kindsIn(flat[k].node, kinds[k]);
            for (const auto& kind : kinds[k]) ++count[kind];
        }
        for (std::size_t k = 0; k < flat.size() && !expanded; ++k)
        {
            const Term t = flat[k];
            const auto shared = [&](const Kind& kind) { return count[kind] > 1; };
            if (t.node->op != Op::Sum || std::none_of(kinds[k].begin(), kinds[k].end(), shared)) continue;
            flat.erase(flat.begin() + k);
            for (const auto& i : t.node->inputs)
            {
                const auto [coef, node] = splitScale(i);
                flat.push_back({ t.coef * coef, node });
            }
            expanded = true;
        }
    }

    // collect
    struct Group
    {
        Kind kind;
        NodePtr node;
        SReal coef { 0 };
        SReal a { 0 }, b { 0 }; // factors of a GradientDerivative
        int size { 0 };
    };
    type::vector<Group> groups;
    for (const auto& t : flat)
    {
        if (t.node->isZero()) continue; // the domain of the sum is kept by the caller
        const Kind kind = kindOf(t.node);
        auto group = std::find_if(groups.begin(), groups.end(), [&](const Group& g) { return g.kind == kind; });
        if (group == groups.end()) group = groups.insert(groups.end(), Group { kind, t.node });
        group->coef += t.coef;
        group->a += t.coef * t.node->factor;
        group->b += t.coef * t.node->factor2;
        ++group->size;
    }

    type::vector<NodePtr> result;
    for (const auto& g : groups)
    {
        NodePtr term;
        if (g.node->op == Op::GradientDerivative && g.size > 1)
        {
            const auto& in = g.node->inputs;
            term = gradientDerivative(g.node->scalarFunction, in[0], in[1], in[2], g.a, g.b);
        }
        else
        {
            term = scale(g.coef, g.node);
        }
        if (!term->isZero()) result.push_back(term);
    }
    return result;
}

NodePtr Graph::sum(const type::vector<NodePtr>& terms)
{
    // 1. the sum lives on the union of the states of its terms
    const Space space = terms.at(0)->space;
    StateList domain;
    for (const auto& t : terms)
    {
        if (t->space != space) throw std::invalid_argument("expression: sum of expressions of different spaces");
        domain = unionOf(domain, t->states);
    }

    // 2. drop the zeros, add the constants
    type::vector<NodePtr> kept;
    SReal constant = 0;
    for (const auto& t : terms)
    {
        if (t->op == Op::Constant) constant += t->factor;
        else if (!t->isZero()) kept.push_back(t);
    }
    if (constant != 0) kept.push_back(this->constant(constant));
    kept = collectLikeTerms(kept);
    if (kept.empty()) return zero(space, domain);

    // 3. a common factor goes out: a u + a v = a (u + v)
    const SReal common = splitScale(kept.front()).first;
    if (kept.size() > 1 && common != 1
        && std::all_of(kept.begin(), kept.end(), [&](const NodePtr& t) { return splitScale(t).first == common; }))
    {
        type::vector<NodePtr> unscaled { zero(space, domain) }; // keeps the domain
        for (const auto& t : kept) unscaled.push_back(t->inputs[0]);
        return scale(common, sum(unscaled));
    }

    // 4. keep the domain: zero on the states no term covers
    StateList covered;
    for (const auto& t : kept) covered = unionOf(covered, t->states);
    if (covered != domain)
    {
        StateList missing;
        std::set_difference(domain.begin(), domain.end(), covered.begin(), covered.end(), std::back_inserter(missing));
        kept.push_back(zero(space, missing));
    }
    if (kept.size() == 1) return kept.front();

    Node n;
    n.op = Op::Sum;
    n.space = space;
    n.states = domain;
    n.inputs = kept;
    std::sort(n.inputs.begin(), n.inputs.end(), [](const NodePtr& a, const NodePtr& b) { return a->id < b->id; });
    return make(std::move(n));
}

NodePtr Graph::scale(SReal factor, const NodePtr& u)
{
    if (factor == 1 || u->isZero()) return u;
    if (factor == 0) return zero(u->space, u->states);
    if (u->op == Op::Constant) return constant(factor * u->factor);
    if (u->op == Op::Scale) return scale(factor * u->factor, u->inputs[0]);

    Node n;
    n.op = Op::Scale;
    n.space = u->space;
    n.states = u->states;
    n.inputs.assign({ u });
    n.factor = factor;
    return make(std::move(n));
}

NodePtr Graph::retract(const NodePtr& x, const NodePtr& t)
{
    if (x->space != Space::Point || t->space != Space::Tangent)
    {
        throw std::invalid_argument("expression: retract expects a point and a tangent");
    }
    if (t->isZero()) return x;

    Node n;
    n.op = Op::Retract;
    n.space = Space::Point;
    n.states = x->states;
    n.inputs.assign({ x, t });
    return make(std::move(n));
}

NodePtr Graph::project(const NodePtr& u)
{
    if (u->isZero() || u->op == Op::Project) return u; // P 0 = 0, P P = P
    const auto [a, unscaled] = splitScale(u);

    Node n;
    n.op = Op::Project;
    n.space = u->space;
    n.states = u->states;
    n.inputs.assign({ unscaled });
    return scale(a, make(std::move(n)));
}

NodePtr Graph::squaredNorm(const NodePtr& u)
{
    if (u->space == Space::Point || u->space == Space::Scalar)
    {
        throw std::invalid_argument("expression: squared norm of a point or a scalar");
    }
    if (u->isZero()) return constant(0);

    Node n;
    n.op = Op::SquaredNorm;
    n.inputs.assign({ u });
    return make(std::move(n));
}

NodePtr Graph::dot(const NodePtr& c, const NodePtr& t)
{
    if (c->space == Space::Tangent && t->space == Space::Cotangent) return dot(t, c);
    if (c->space != Space::Cotangent || t->space != Space::Tangent)
    {
        throw std::invalid_argument("expression: a dot product pairs a cotangent and a tangent");
    }
    if (c->isZero() || t->isZero()) return constant(0);
    const auto [a, cu] = splitScale(c);
    const auto [b, tu] = splitScale(t);

    Node n;
    n.op = Op::Dot;
    n.inputs.assign({ cu, tu });
    return scale(a * b, make(std::move(n)));
}

NodePtr Graph::map(core::BaseMapping* phi, const NodePtr& x)
{
    Node n;
    n.op = Op::Map;
    n.space = Space::Point;
    n.mapping = phi;
    n.inputs.assign({ x });
    n.states = statesOf(phi->getMechTo());
    return make(std::move(n));
}

NodePtr Graph::pushforward(core::BaseMapping* phi, const NodePtr& x, const NodePtr& t)
{
    if (t->isZero()) return zero(Space::Tangent, statesOf(phi->getMechTo()));
    const auto [a, unscaled] = splitScale(t);

    Node n;
    n.op = Op::Pushforward;
    n.space = Space::Tangent;
    n.mapping = phi;
    n.inputs.assign({ x, unscaled });
    n.states = statesOf(phi->getMechTo());
    n.linearization = map(phi, x);
    return scale(a, make(std::move(n)));
}

NodePtr Graph::pullback(core::BaseMapping* phi, const NodePtr& x, const NodePtr& c)
{
    if (c->isZero()) return zero(Space::Cotangent, statesOf(phi->getMechFrom()));
    const auto [a, unscaled] = splitScale(c);

    Node n;
    n.op = Op::Pullback;
    n.space = Space::Cotangent;
    n.mapping = phi;
    n.inputs.assign({ x, unscaled });
    n.states = statesOf(phi->getMechFrom());
    n.linearization = map(phi, x);
    return scale(a, make(std::move(n)));
}

NodePtr Graph::pullbackDerivative(core::BaseMapping* phi, const NodePtr& x, const NodePtr& c, const NodePtr& t)
{
    if (c->isZero() || t->isZero()) return zero(Space::Cotangent, statesOf(phi->getMechFrom()));
    const auto [a, cu] = splitScale(c);
    const auto [b, tu] = splitScale(t);

    Node n;
    n.op = Op::PullbackDerivative;
    n.space = Space::Cotangent;
    n.mapping = phi;
    n.inputs.assign({ x, cu, tu });
    n.states = statesOf(phi->getMechFrom());
    n.linearization = map(phi, x);
    return scale(a * b, make(std::move(n)));
}

NodePtr Graph::value(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r)
{
    Node n;
    n.op = Op::Value;
    n.scalarFunction = psi;
    n.inputs.assign({ y, r });
    return make(std::move(n));
}

NodePtr Graph::gradient(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r)
{
    Node n;
    n.op = Op::Gradient;
    n.space = Space::Cotangent;
    n.scalarFunction = psi;
    n.inputs.assign({ y, r });
    n.states = statesOf(psi);
    return make(std::move(n));
}

NodePtr Graph::gradientDerivative(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r,
                                  const NodePtr& t, SReal a, SReal b)
{
    if (t->isZero() || (a == 0 && b == 0)) return zero(Space::Cotangent, statesOf(psi));
    const auto [s, unscaled] = splitScale(t);

    Node n;
    n.op = Op::GradientDerivative;
    n.space = Space::Cotangent;
    n.scalarFunction = psi;
    n.inputs.assign({ y, r, unscaled });
    n.states = statesOf(psi);
    n.factor = a;
    n.factor2 = b;
    n.linearization = gradient(psi, y, r);
    return scale(s, make(std::move(n)));
}

NodePtr Graph::metricProduct(core::behavior::BaseMass* mu, const NodePtr& y, const NodePtr& t)
{
    if (t->isZero()) return zero(Space::Cotangent, statesOf(mu));
    const auto [s, unscaled] = splitScale(t);

    Node n;
    n.op = Op::MetricProduct;
    n.space = Space::Cotangent;
    n.metric = mu;
    n.inputs.assign({ y, unscaled });
    n.states = statesOf(mu);
    return scale(s, make(std::move(n)));
}

NodePtr Graph::substitute(const NodePtr& root, const std::map<const Node*, NodePtr>& substitutions)
{
    std::unordered_map<const Node*, NodePtr> done;
    std::function<NodePtr(const NodePtr&)> rebuild = [&](const NodePtr& n) -> NodePtr
    {
        if (const auto it = substitutions.find(n.get()); it != substitutions.end()) return it->second;
        if (const auto it = done.find(n.get()); it != done.end()) return it->second;

        type::vector<NodePtr> in;
        for (const auto& i : n->inputs) in.push_back(rebuild(i));

        NodePtr result = n;
        if (in != n->inputs)
        {
            switch (n->op)
            {
                case Op::Variable: case Op::Zero: case Op::Constant: break;
                case Op::Join: result = join(in); break;
                case Op::Sum: result = sum(in); break;
                case Op::Scale: result = scale(n->factor, in[0]); break;
                case Op::Retract: result = retract(in[0], in[1]); break;
                case Op::Project: result = project(in[0]); break;
                case Op::SquaredNorm: result = squaredNorm(in[0]); break;
                case Op::Dot: result = dot(in[0], in[1]); break;
                case Op::Map: result = map(n->mapping, in[0]); break;
                case Op::Pushforward: result = pushforward(n->mapping, in[0], in[1]); break;
                case Op::Pullback: result = pullback(n->mapping, in[0], in[1]); break;
                case Op::PullbackDerivative: result = pullbackDerivative(n->mapping, in[0], in[1], in[2]); break;
                case Op::Value: result = value(n->scalarFunction, in[0], in[1]); break;
                case Op::Gradient: result = gradient(n->scalarFunction, in[0], in[1]); break;
                case Op::GradientDerivative:
                    result = gradientDerivative(n->scalarFunction, in[0], in[1], in[2], n->factor, n->factor2);
                    break;
                case Op::MetricProduct: result = metricProduct(n->metric, in[0], in[1]); break;
            }
        }
        return done[n.get()] = result;
    };
    return rebuild(root);
}

type::vector<const Node*> topologicalOrder(const type::vector<NodePtr>& roots, bool withLinearizations)
{
    type::vector<const Node*> order;
    std::unordered_set<const Node*> visited;
    std::function<void(const Node*)> visit = [&](const Node* n)
    {
        if (!n || !visited.insert(n).second) return;
        for (const auto& in : n->inputs) visit(in.get());
        if (withLinearizations) visit(n->linearization.get());
        order.push_back(n);
    };
    for (const auto& r : roots) visit(r.get());
    return order;
}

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

LinOp substitute(const LinOp& op, const Field& what, const Field& by)
{
    if (op.isZero()) return op;
    return { op.graph(), op.seed(), op.graph()->substitute(op.output(), { { what.node().get(), by.node() } }) };
}

Field LinOp::operator()(const Field& t) const
{
    if (isZero()) return { t.graph(), t.graph()->zero(Space::Cotangent, m_output ? m_output->states : t.node()->states) };
    return { m_graph, m_graph->substitute(m_output, { { m_seed.get(), t.node() } }) };
}

LinOp operator+(const LinOp& a, const LinOp& b)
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

LinOp operator-(const LinOp& a, const LinOp& b) { return a + (-1 * b); }
LinOp operator-(const LinOp& a) { return -1 * a; }

LinOp operator*(SReal a, const LinOp& op)
{
    if (op.isZero()) return op;
    return { op.graph(), op.seed(), op.graph()->scale(a, op.output()) };
}

}  // namespace sofa::simulation::expression
