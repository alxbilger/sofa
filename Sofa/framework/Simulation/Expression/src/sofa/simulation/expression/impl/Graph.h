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

#include <sofa/simulation/expression/config.h>
#include <sofa/core/fwd.h>
#include <sofa/type/vector.h>

#include <compare>
#include <map>
#include <memory>
#include <string>

/**
 * @file Graph.h
 * @brief The internal representation of the expressions: a graph of nodes, each node being
 * one call of a component (or a simple operation on vectors). Users manipulate the handles of
 * Expression.h; the nodes and the Graph are used by the other files of the library.
 */
namespace sofa::simulation::expression
{

/// What the value of a node is.
enum class Space
{
    Scalar,     ///< a real number
    Point,      ///< positions, one vector per state
    Tangent,    ///< e.g. velocities or displacements, one vector per state
    Cotangent   ///< e.g. gradients or forces, one vector per state
};

/// What a node computes. Inputs are in parentheses.
enum class Operation
{
    Variable,           ///< a named value, stored in a vector (see Context)
    Zero,               ///< zero, on some states
    Constant,           ///< a real number (Node::factor)

    Join,               ///< (pieces...) fields on different states, seen as one field
    Sum,                ///< (terms...)
    Scale,              ///< (u) factor * u
    Retract,            ///< (x, t) the point x moved along the tangent t: x (+) t
    Project,            ///< (u) projection on the admissible directions (projective constraints)
    SquaredNorm,        ///< (u) |u|^2
    Dot,                ///< (c, t) <c, t>: a cotangent applied to a tangent (e.g. a work)

    Map,                ///< (x) phi(x)                       BaseMapping::apply
    Pushforward,        ///< (x, t) J(x) t                    BaseMapping::applyJ
    Pullback,           ///< (x, c) J(x)^T c                  BaseMapping::applyJT
    PullbackDerivative, ///< (x, c, t) d(J(x)^T c)/dx t       BaseMapping::applyDJT

    Value,              ///< (y, r) psi(y)                    BaseForceField::getPotentialEnergy
    Gradient,           ///< (y, r) g = dpsi/dy               BaseForceField::addForce (adds -g)
    GradientDerivative, ///< (y, r, t) (a dg/dy + b dg/dr) t  BaseForceField::addDForce
    MetricProduct       ///< (y, t) M(y) t                    BaseMass::addMDx
};

SOFA_SIMULATION_EXPRESSION_API const char* toString(Operation operation);

struct Node;
using NodePtr = std::shared_ptr<const Node>;
using StateList = sofa::type::vector<core::behavior::BaseMechanicalState*>;

/// A node of an expression. Nodes are immutable and created by a Graph.
struct SOFA_SIMULATION_EXPRESSION_API Node
{
    Operation operation { Operation::Zero };
    Space space { Space::Scalar };
    sofa::type::vector<NodePtr> inputs;
    StateList states;     ///< states the value lives on (sorted). Empty for a scalar.

    core::BaseMapping* mapping { nullptr };                     ///< Map, Pushforward, Pullback...
    core::behavior::BaseForceField* scalarFunction { nullptr }; ///< Value, Gradient...
    core::behavior::BaseMass* metric { nullptr };               ///< MetricProduct

    SReal factor { 1 };       ///< Scale, Constant: the number ; GradientDerivative: the factor of dg/dy (the Hessian)
    SReal secondFactor { 0 }; ///< GradientDerivative: the factor of dg/dr
    std::string name;         ///< Variable: its name

    /**
     * Node computed before this one, because its component call prepares this one: a mapping
     * computes its Jacobian in apply (Map), a force field its stiffness in addForce (Gradient).
     * It is set for Pushforward, Pullback, PullbackDerivative (-> Map) and GradientDerivative
     * (-> Gradient). It is not an input: it is never differentiated.
     */
    NodePtr linearization;

    std::size_t id { 0 }; ///< creation order in the Graph

    [[nodiscard]] bool isField() const { return space != Space::Scalar; }
    [[nodiscard]] bool isZero() const { return operation == Operation::Zero || (operation == Operation::Constant && factor == 0); }
    [[nodiscard]] std::string label() const; ///< e.g. "Map[phi]", for error messages
};

/**
 * @brief Creates the nodes. Building the same node twice returns the same node, so that a
 * sub-expression shared by an expression and its derivative is computed once.
 *
 * The builders simplify their result: scale(1, u) = u, scale(a, scale(b, u)) = scale(a*b, u),
 * zero terms are dropped, linear operations of zero are zero, and a linear operation pulls the
 * factor of its linear input out (J^T (a c) = a J^T c).
 */
class SOFA_SIMULATION_EXPRESSION_API Graph
{
public:
    // Leaves
    NodePtr variable(Space space, const StateList& states, const std::string& name);
    NodePtr freshVariable(Space space, const StateList& states, const std::string& prefix); ///< "prefix#k"
    NodePtr zero(Space space, const StateList& states);
    NodePtr constant(SReal value);

    // Operations on vectors
    NodePtr join(const sofa::type::vector<NodePtr>& pieces);
    NodePtr sum(const sofa::type::vector<NodePtr>& terms);
    NodePtr scale(SReal factor, const NodePtr& field);
    NodePtr retract(const NodePtr& point, const NodePtr& tangent);
    NodePtr project(const NodePtr& field);
    NodePtr squaredNorm(const NodePtr& field);
    NodePtr dot(const NodePtr& cotangent, const NodePtr& tangent);

    // Calls of a mapping
    NodePtr map(core::BaseMapping* mapping, const NodePtr& point);
    NodePtr pushforward(core::BaseMapping* mapping, const NodePtr& point, const NodePtr& tangent);
    NodePtr pullback(core::BaseMapping* mapping, const NodePtr& point, const NodePtr& cotangent);
    NodePtr pullbackDerivative(core::BaseMapping* mapping, const NodePtr& point, const NodePtr& cotangent,
                               const NodePtr& tangent);

    // Calls of a force field (a scalar function) and of a mass (a metric)
    NodePtr value(core::behavior::BaseForceField* forceField, const NodePtr& point, const NodePtr& rate);
    NodePtr gradient(core::behavior::BaseForceField* forceField, const NodePtr& point, const NodePtr& rate);
    NodePtr gradientDerivative(core::behavior::BaseForceField* forceField, const NodePtr& point, const NodePtr& rate,
                               const NodePtr& tangent, SReal hessianFactor, SReal rateDerivativeFactor);
    NodePtr metricProduct(core::behavior::BaseMass* mass, const NodePtr& point, const NodePtr& tangent);

    /// @p root in which every node of @p substitutions is replaced by its image.
    NodePtr substitute(const NodePtr& root, const std::map<const Node*, NodePtr>& substitutions);

private:
    /// The node, or the identical node already in the graph.
    NodePtr make(Node&& node);

    /// The node built again, with other inputs (and simplified by the builders).
    NodePtr rebuildWithInputs(const Node& node, const sofa::type::vector<NodePtr>& inputs);

    NodePtr substituteInto(const NodePtr& node, const std::map<const Node*, NodePtr>& substitutions,
                           std::map<const Node*, NodePtr>& alreadySubstituted);

    sofa::type::vector<NodePtr> collectLikeTerms(const sofa::type::vector<NodePtr>& terms);

    /// What makes two nodes identical
    struct Key
    {
        Operation operation;
        Space space;
        const void* component;
        std::vector<const Node*> inputs;
        StateList states;
        SReal factor;
        SReal secondFactor;
        std::string name;

        auto operator<=>(const Key&) const = default;
    };

    std::map<Key, NodePtr> m_nodes;
    std::size_t m_numberOfFreshVariables { 0 };
};

/// The nodes reachable from @p roots, each one after its inputs (and after its linearization if
/// @p withLinearizations).
SOFA_SIMULATION_EXPRESSION_API sofa::type::vector<const Node*> topologicalOrder(
    const sofa::type::vector<NodePtr>& roots, bool withLinearizations);

/// Union of two sorted lists of states.
SOFA_SIMULATION_EXPRESSION_API StateList unionOf(const StateList& first, const StateList& second);

}  // namespace sofa::simulation::expression
