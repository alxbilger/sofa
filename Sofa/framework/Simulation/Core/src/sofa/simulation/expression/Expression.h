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

#include <sofa/simulation/config.h>
#include <sofa/core/fwd.h>
#include <sofa/type/vector.h>

#include <compare>
#include <map>
#include <memory>
#include <string>

/**
 * @file Expression.h
 * @brief Expressions: a graph of nodes, each node being one call of a component (or a simple
 * operation on vectors). Building an expression evaluates nothing.
 *
 * Users manipulate the handles at the end of this file (Scalar, Field, LinOp). The nodes and
 * the Graph are the internal representation, used by the other files of the library.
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
enum class Op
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

SOFA_SIMULATION_CORE_API const char* toString(Op op);

struct Node;
using NodePtr = std::shared_ptr<const Node>;
using StateList = sofa::type::vector<core::behavior::BaseMechanicalState*>;

/// A node of an expression. Nodes are immutable and created by a Graph.
struct SOFA_SIMULATION_CORE_API Node
{
    Op op { Op::Zero };
    Space space { Space::Scalar };
    sofa::type::vector<NodePtr> inputs;
    StateList states;     ///< states the value lives on (sorted). Empty for a scalar.

    core::BaseMapping* mapping { nullptr };                     ///< Map, Pushforward, Pullback...
    core::behavior::BaseForceField* scalarFunction { nullptr }; ///< Value, Gradient...
    core::behavior::BaseMass* metric { nullptr };               ///< MetricProduct

    SReal factor { 1 };   ///< Scale, Constant: the number ; GradientDerivative: a
    SReal factor2 { 0 };  ///< GradientDerivative: b
    std::string name;     ///< Variable: its name

    /**
     * Node computed before this one, because its component call prepares this one: a mapping
     * computes its Jacobian in apply (Map), a force field its stiffness in addForce (Gradient).
     * It is set for Pushforward, Pullback, PullbackDerivative (-> Map) and GradientDerivative
     * (-> Gradient). It is not an input: it is never differentiated.
     */
    NodePtr linearization;

    std::size_t id { 0 }; ///< creation order in the Graph

    [[nodiscard]] bool isField() const { return space != Space::Scalar; }
    [[nodiscard]] bool isZero() const { return op == Op::Zero || (op == Op::Constant && factor == 0); }
    [[nodiscard]] std::string label() const; ///< e.g. "Map[phi]", for error messages
};

/**
 * @brief Creates the nodes. Building the same node twice returns the same node, so that a
 * sub-expression shared by an expression and its derivative is computed once.
 *
 * The builders simplify their result: scale(1, u) = u, scale(a, scale(b, u)) = scale(a*b, u),
 * zero terms are dropped, linear ops of zero are zero, and a linear op pulls the factor of its
 * linear input out (J^T (a c) = a J^T c).
 */
class SOFA_SIMULATION_CORE_API Graph
{
public:
    NodePtr variable(Space space, const StateList& states, const std::string& name);
    NodePtr freshVariable(Space space, const StateList& states, const std::string& prefix); ///< "prefix#k"
    NodePtr zero(Space space, const StateList& states);
    NodePtr constant(SReal value);

    NodePtr join(const sofa::type::vector<NodePtr>& pieces);
    NodePtr sum(const sofa::type::vector<NodePtr>& terms);
    NodePtr scale(SReal factor, const NodePtr& u);
    NodePtr retract(const NodePtr& x, const NodePtr& t);
    NodePtr project(const NodePtr& u);
    NodePtr squaredNorm(const NodePtr& u);
    NodePtr dot(const NodePtr& c, const NodePtr& t);

    NodePtr map(core::BaseMapping* phi, const NodePtr& x);
    NodePtr pushforward(core::BaseMapping* phi, const NodePtr& x, const NodePtr& t);
    NodePtr pullback(core::BaseMapping* phi, const NodePtr& x, const NodePtr& c);
    NodePtr pullbackDerivative(core::BaseMapping* phi, const NodePtr& x, const NodePtr& c, const NodePtr& t);

    NodePtr value(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r);
    NodePtr gradient(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r);
    NodePtr gradientDerivative(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r,
                               const NodePtr& t, SReal a, SReal b);

    NodePtr metricProduct(core::behavior::BaseMass* mu, const NodePtr& y, const NodePtr& t);

    /// @p root in which every node of @p substitutions is replaced by its image.
    NodePtr substitute(const NodePtr& root, const std::map<const Node*, NodePtr>& substitutions);

private:
    NodePtr make(Node&& node);
    sofa::type::vector<NodePtr> collectLikeTerms(const sofa::type::vector<NodePtr>& terms);

    struct Key
    {
        Op op;
        Space space;
        const void* component;
        std::vector<const Node*> inputs;
        StateList states;
        SReal factor, factor2;
        std::string name;
        auto operator<=>(const Key&) const = default;
    };
    std::map<Key, NodePtr> m_nodes;
    std::size_t m_nbFreshVariables { 0 };
};

/// The nodes reachable from @p roots, each one after its inputs (and its linearization if
/// @p withLinearizations).
SOFA_SIMULATION_CORE_API sofa::type::vector<const Node*> topologicalOrder(
    const sofa::type::vector<NodePtr>& roots, bool withLinearizations);

/// Union of two sorted state lists.
SOFA_SIMULATION_CORE_API StateList unionOf(const StateList& a, const StateList& b);

/*****************************************************************************************
 * Handles: what users manipulate. Cheap to copy; they keep their Graph alive.
 *****************************************************************************************/

class SOFA_SIMULATION_CORE_API Expr
{
public:
    Expr() = default;
    Expr(std::shared_ptr<Graph> graph, NodePtr node) : m_graph(std::move(graph)), m_node(std::move(node)) {}

    [[nodiscard]] const NodePtr& node() const { return m_node; }
    [[nodiscard]] const std::shared_ptr<Graph>& graph() const { return m_graph; }
    [[nodiscard]] bool isNull() const { return m_node == nullptr; }

protected:
    std::shared_ptr<Graph> m_graph;
    NodePtr m_node;
};

/// A real number, e.g. an energy.
class SOFA_SIMULATION_CORE_API Scalar : public Expr
{
public:
    using Expr::Expr;
};

/// A point, tangent or cotangent field: one vector per state.
class SOFA_SIMULATION_CORE_API Field : public Expr
{
public:
    using Expr::Expr;
    [[nodiscard]] Space space() const { return m_node->space; }
};

/**
 * @brief A linear operator, e.g. a Hessian. It is an expression linear in a variable, its
 * seed: applying the operator to t replaces the seed by t. A null output is the zero operator.
 */
class SOFA_SIMULATION_CORE_API LinOp
{
public:
    LinOp() = default;
    LinOp(std::shared_ptr<Graph> graph, NodePtr seed, NodePtr output)
        : m_graph(std::move(graph)), m_seed(std::move(seed)), m_output(std::move(output)) {}

    [[nodiscard]] const NodePtr& seed() const { return m_seed; }
    [[nodiscard]] const NodePtr& output() const { return m_output; }
    [[nodiscard]] const std::shared_ptr<Graph>& graph() const { return m_graph; }
    [[nodiscard]] bool isZero() const { return m_output == nullptr || m_output->isZero(); }

    /// The operator applied to @p t.
    [[nodiscard]] Field operator()(const Field& t) const;

private:
    std::shared_ptr<Graph> m_graph;
    NodePtr m_seed;
    NodePtr m_output;
};

SOFA_SIMULATION_CORE_API Scalar operator+(const Scalar& a, const Scalar& b);
SOFA_SIMULATION_CORE_API Scalar operator*(SReal a, const Scalar& s);
SOFA_SIMULATION_CORE_API Field operator+(const Field& a, const Field& b);
SOFA_SIMULATION_CORE_API Field operator-(const Field& a, const Field& b);
SOFA_SIMULATION_CORE_API Field operator-(const Field& a);
SOFA_SIMULATION_CORE_API Field operator*(SReal a, const Field& f);
SOFA_SIMULATION_CORE_API LinOp operator+(const LinOp& a, const LinOp& b);
SOFA_SIMULATION_CORE_API LinOp operator-(const LinOp& a, const LinOp& b);
SOFA_SIMULATION_CORE_API LinOp operator-(const LinOp& a);
SOFA_SIMULATION_CORE_API LinOp operator*(SReal a, const LinOp& op);

/// The point x moved along the tangent t: x (+) t.
SOFA_SIMULATION_CORE_API Field retract(const Field& x, const Field& t);

/// |u|^2, for a tangent or a cotangent field.
SOFA_SIMULATION_CORE_API Scalar squaredNorm(const Field& u);

/// <c, t>: a cotangent applied to a tangent, e.g. a force and a displacement give a work. The
/// order of the arguments does not matter.
SOFA_SIMULATION_CORE_API Scalar dot(const Field& c, const Field& t);

/**
 * @brief @p e in which the sub-expression @p what is replaced by @p by.
 *
 * Typical use: write an expression at a point x, then make x a function of another variable
 * (x = x0 (+) h v), so that differentiating with respect to v follows the dependency.
 */
SOFA_SIMULATION_CORE_API Field substitute(const Field& e, const Field& what, const Field& by);
SOFA_SIMULATION_CORE_API Scalar substitute(const Scalar& e, const Field& what, const Field& by);
SOFA_SIMULATION_CORE_API LinOp substitute(const LinOp& op, const Field& what, const Field& by);

}  // namespace sofa::simulation::expression
