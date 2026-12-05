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

void checkIsVariable(const Field& wrt)
{
    if (wrt.isNull() || wrt.node()->operation != Operation::Variable)
    {
        throw std::invalid_argument("expression: differentiation is only supported with respect to a Variable");
    }
}

std::unordered_set<const Node*> nodesDependingOn(const type::vector<const Node*>& order, const Node* wrt)
{
    std::unordered_set<const Node*> depends;
    for (const Node* n : order)
    {
        if (n == wrt)
        {
            depends.insert(n);
            continue;
        }
        for (const auto& in : n->inputs)
        {
            if (depends.contains(in.get()))
            {
                depends.insert(n);
                break;
            }
        }
    }
    return depends;
}

/// Forward sweep: tangent of @p root when @p wrt moves along @p tangent. nullptr means zero.
NodePtr forwardSweep(Graph& g, const NodePtr& root, const Node* wrt, const NodePtr& tangent, const DiffOptions& options)
{
    const auto order = topologicalOrder({root}, false);
    std::unordered_map<const Node*, NodePtr> tangents;
    tangents[wrt] = tangent;

    for (const Node* n : order)
    {
        if (n == wrt) continue;

        type::vector<NodePtr> dInputs;
        bool any = false;
        for (const auto& in : n->inputs)
        {
            const auto it = tangents.find(in.get());
            dInputs.push_back(it != tangents.end() ? it->second : nullptr);
            any |= dInputs.back() != nullptr;
        }
        if (!any) continue; // independent of wrt: pruned

        if (auto d = jvpRule(g, *n, dInputs, options))
        {
            tangents[n] = d;
        }
    }

    const auto it = tangents.find(root.get());
    return it != tangents.end() ? it->second : nullptr;
}

/// Reverse sweep: cotangent on @p wrt of the output cotangent @p seed placed on @p root.
NodePtr reverseSweep(Graph& g, const NodePtr& root, const NodePtr& wrt, const NodePtr& seed, const DiffOptions& options)
{
    const auto order = topologicalOrder({root}, false);
    const auto depends = nodesDependingOn(order, wrt.get());

    std::unordered_map<const Node*, type::vector<NodePtr>> contributions;
    contributions[root.get()].push_back(seed);

    for (auto it = order.rbegin(); it != order.rend(); ++it)
    {
        const Node* n = *it;
        if (n == wrt.get() || !depends.contains(n)) continue;

        const auto found = contributions.find(n);
        if (found == contributions.end()) continue;
        const NodePtr ct = g.sum(found->second);

        const auto perInput = vjpRule(g, *n, ct);
        for (std::size_t i = 0; i < n->inputs.size(); ++i)
        {
            const Node* input = n->inputs[i].get();
            if (!depends.contains(input)) continue; // pruned

            if (perInput[i].missing)
            {
                handleMissingRule(*n, perInput[i].missing, options);
                continue;
            }
            if (perInput[i].value && !perInput[i].value->isZero())
            {
                contributions[input].push_back(perInput[i].value);
            }
        }
    }

    // the result is dual to wrt, and always covers its states (zero where nothing contributes)
    const Space dual = wrt->space == Space::Cotangent ? Space::Tangent : Space::Cotangent;
    type::vector<NodePtr> terms = { g.zero(dual, wrt->states) };
    if (const auto it = contributions.find(wrt.get()); it != contributions.end())
    {
        terms.insert(terms.end(), it->second.begin(), it->second.end());
    }
    return g.sum(terms);
}

}  // namespace

Field grad(const Scalar& s, const Field& wrt, const DiffOptions& options)
{
    checkIsVariable(wrt);
    auto& g = *s.graph();
    return { s.graph(), reverseSweep(g, s.node(), wrt.node(), g.constant(1), options) };
}

LinearOperator grad(const Field& f, const Field& wrt, const DiffOptions& options)
{
    checkIsVariable(wrt);
    auto& g = *f.graph();
    const auto seed = g.freshVariable(tangentSpaceOf(wrt.space()), wrt.node()->states, "d" + wrt.node()->name);
    return { f.graph(), seed, forwardSweep(g, f.node(), wrt.node().get(), seed, options) };
}

Field jvp(const Field& f, const Field& wrt, const Field& t, const DiffOptions& options)
{
    checkIsVariable(wrt);
    auto& g = *f.graph();
    auto d = forwardSweep(g, f.node(), wrt.node().get(), t.node(), options);
    return { f.graph(), d ? d : g.zero(tangentSpaceOf(f.space()), f.node()->states) };
}

Field vjp(const Field& f, const Field& wrt, const Field& c, const DiffOptions& options)
{
    checkIsVariable(wrt);
    auto& g = *f.graph();
    return { f.graph(), reverseSweep(g, f.node(), wrt.node(), c.node(), options) };
}

LinearOperator transpose(const LinearOperator& linearOperator, const DiffOptions& options)
{
    auto& g = *linearOperator.graph();
    const auto seed = g.freshVariable(Space::Tangent, linearOperator.isZero() ? StateList{} : linearOperator.output()->states, "adjoint");
    if (linearOperator.isZero())
    {
        return { linearOperator.graph(), seed, nullptr };
    }
    // the operator is linear in its seed: its VJP with respect to the seed is its adjoint
    return { linearOperator.graph(), seed, reverseSweep(g, linearOperator.output(), linearOperator.seed(), seed, options) };
}

}  // namespace sofa::simulation::expression
