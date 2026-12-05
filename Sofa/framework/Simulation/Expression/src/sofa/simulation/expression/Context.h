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
#pragma once

#include <sofa/simulation/expression/Expression.h>
#include <sofa/core/MultiVecId.h>
#include <sofa/core/VecId.h>

namespace sofa::simulation
{
class MappingGraph;
}

namespace sofa::simulation::expression
{

/**
 * @brief Entry point: builds expressions from the components of a MappingGraph.
 *
 * The MappingGraph defines a composite function. For root point x and root rate r:
 * @f[
 *     \Psi(x; r) = \sum_k \psi_k\big(\varphi_k(x);\ J_k(x)\, r\big)
 * @f]
 * where phi_k is the composition of mappings from the root states to the states of the
 * scalar function psi_k. The Context only builds the expression of Psi: nothing is evaluated.
 *
 * Variables are the storage of the computation:
 * - point(), tangent(), cotangent() are bound to vectors of the scene (e.g. vec_id::position),
 *   which a Program reads, and writes when they are assigned;
 * - newPoint(), newTangent() are vectors owned by the Program (allocated on first use, zero).
 */
class SOFA_SIMULATION_EXPRESSION_API Context
{
public:
    explicit Context(const MappingGraph& mappingGraph);

    [[nodiscard]] const std::shared_ptr<Graph>& graph() const { return m_graph; }
    [[nodiscard]] const MappingGraph& mappingGraph() const { return m_mappingGraph; }

    /// Point variable on the root states, bound to a vector of the scene.
    Field point(const std::string& name = "x",
                core::MultiVecCoordId binding = core::vec_id::write_access::position);

    /// Tangent variable on the root states, bound to a vector of the scene.
    Field tangent(const std::string& name = "r",
                  core::MultiVecDerivId binding = core::vec_id::write_access::velocity);

    /// Cotangent variable on the root states, bound to a vector of the scene.
    Field cotangent(const std::string& name,
                    core::MultiVecDerivId binding = core::vec_id::write_access::force);

    /// Point variable on the root states, owned by the Program.
    Field newPoint(const std::string& name);

    /// Tangent variable on the root states, owned by the Program.
    Field newTangent(const std::string& name);

    /// Cotangent variable on the root states, owned by the Program.
    Field newCotangent(const std::string& name);

    /// Projection onto the admissible tangents (or cotangents), defined by the projective
    /// constraints of the mapping graph.
    Field project(const Field& f);

    /// Psi(x; 0): sum of all the scalar functions, composed with the mappings.
    Scalar potential(const Field& x);

    /// Psi(x; r): the rate r is pushed forward through the mappings, and enters the generalized
    /// gradients of the scalar functions (not their values).
    Scalar potential(const Field& x, const Field& r);

    /**
     * @brief Metric of the root space, induced by the metrics of all the states:
     * @f$ M(x) = \sum_k J_k(x)^T M_k J_k(x) @f$, as a lazy operator from tangents to cotangents.
     */
    LinearOperator metric(const Field& x);

    /// Default bindings of the variables created by this Context.
    struct Binding
    {
        core::MultiVecCoordId point;
        core::MultiVecDerivId deriv;
    };
    [[nodiscard]] const std::map<const Node*, Binding>& bindings() const { return m_bindings; }

    [[nodiscard]] const StateList& rootStates() const { return m_rootStates; }

    /// Does the mapping graph still have the components the expressions were built with? If so,
    /// the expressions, and the Programs running them, can be kept (e.g. from a time step to
    /// the next one).
    [[nodiscard]] bool isUpToDate() const;

private:
    using PerState = std::map<const core::BaseState*, NodePtr>;

    /// Expressions of the point (and of the tangent @p t) on every state of the mapping graph.
    void pushforwardToAllStates(const Field& x, const NodePtr& t, PerState& pointOf, PerState& tangentOf);

    /// Sum of the cotangents @p contributions (on any states) pulled back to the root states.
    NodePtr pullbackToRoot(const PerState& pointOf, const sofa::type::vector<NodePtr>& contributions);

    const MappingGraph& m_mappingGraph;
    std::shared_ptr<Graph> m_graph;
    StateList m_rootStates;
    std::map<const Node*, Binding> m_bindings;
    sofa::type::vector<const core::objectmodel::Base*> m_components; ///< of the mapping graph
};

}  // namespace sofa::simulation::expression
