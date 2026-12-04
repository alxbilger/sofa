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

#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>

/**
 * @file Expression.h
 * @brief Symbolic intermediate representation (IR) of the expression library.
 *
 * The IR is a DAG of immutable nodes. The vocabulary is the one of differential geometry, not of
 * a particular physics:
 * - a *state* holds a point of a space, and tangent / cotangent vectors at that point;
 * - a *mapping* is a differentiable map phi between spaces (BaseMapping);
 * - a *scalar function* psi is a real-valued function defined on a space (BaseForceField);
 * - a *metric* mu is a symmetric bilinear form on the tangent vectors of a space (BaseMass).
 *
 * Each primitive node is one call to a virtual method of these components. Nothing is evaluated
 * when nodes are created: evaluation happens only when a Program is compiled from output
 * expressions and run. The translation from the generic ops to the SOFA virtual methods (and
 * their sign conventions) is confined to the lowering (Program.cpp).
 *
 * Nodes are hash-consed in a Graph: building the same call twice (same op, same component,
 * same inputs, same factors) returns the same node. This gives common-subexpression elimination
 * for free, which is how a linearization (e.g. the gradient evaluated before its derivative) is
 * shared between an expression and its derivative.
 */
namespace sofa::simulation::expression
{

/// Mathematical nature of the value of a node.
enum class Space
{
    None,       ///< no value (pure side effect, e.g. a linearization step)
    Scalar,     ///< real number
    Point,      ///< point of a space (primal coordinates), per state
    Tangent,    ///< tangent vector, per state
    Cotangent   ///< cotangent vector (linear form on tangents), per state
};

/// Operations of the IR.
enum class Op
{
    // Leaves
    Variable,   ///< bound to a MultiVecId when evaluated (point, tangent, seed of a LinOp)
    Zero,       ///< zero vector on a set of states
    Constant,   ///< scalar constant (Node::factor)

    // Structural
    Join,       ///< disjoint union of fields living on different states (aliasing, no copy)
    Sum,        ///< sum of fields (on the union of their states) or of scalars
    Scale,      ///< Node::factor * input
    Retract,    ///< point moved along a tangent: x (+) t  (vector addition on vector spaces)
    Project,    ///< projection P onto the admissible (constrained) tangents or cotangents

    // Mapping phi: x -> y
    Map,                      ///< phi(x)
    Pushforward,              ///< J(x) t                      (JVP)
    Pullback,                 ///< J(x)^T c                    (VJP)
    PreparePullbackDerivative,///< linearization of the next op at (x, c)
    PullbackDerivative,       ///< d(J(x)^T c)/dx . t          (second-order term of the pullback)

    // Scalar function psi(y; r) on a space. r is an optional tangent input (a rate) which the
    // value does not depend on, but which may enter the generalized gradient (dissipative terms).
    Value,                    ///< psi(y)   (inputs: y, r ; the value does not depend on r)
    Gradient,                 ///< g(y, r) = d psi / dy (generalized)
    GradientDerivative,       ///< (a dg/dy + b dg/dr) t      (a = factor, b = factor2)

    // Metric mu on the tangent space of a space (a symmetric positive operator M(y))
    MetricProduct             ///< M(y) t                      (cotangent)
};

SOFA_SIMULATION_CORE_API const char* toString(Op op);
SOFA_SIMULATION_CORE_API const char* toString(Space space);

class Graph;
struct Node;
using NodePtr = std::shared_ptr<const Node>;
using StateList = sofa::type::vector<core::behavior::BaseMechanicalState*>;

/**
 * @brief Immutable node of the expression DAG.
 *
 * Inputs, by op:
 * - Map(x), Pushforward(x, t), Pullback(x, c), PreparePullbackDerivative(x, c),
 *   PullbackDerivative(x, c, t)
 * - Value(y, r), Gradient(y, r), GradientDerivative(y, r, t)
 * - MetricProduct(y, t)
 * - Join(pieces...), Sum(terms...), Scale(input), Retract(x, t), Project(input)
 */
struct SOFA_SIMULATION_CORE_API Node
{
    Op op { Op::Zero };
    Space space { Space::None };

    core::BaseMapping* mapping { nullptr };                     ///< mapping ops only
    core::behavior::BaseForceField* scalarFunction { nullptr }; ///< scalar function ops only
    core::behavior::BaseMass* metric { nullptr };               ///< metric ops only

    sofa::type::vector<NodePtr> inputs;

    /// States on which the value of this node lives (sorted, unique). Empty for scalars.
    StateList states;

    SReal factor { 1 };   ///< Scale: factor ; Constant: value ; GradientDerivative: a
    SReal factor2 { 0 };  ///< GradientDerivative: b

    std::string name;     ///< Variable: name (unique within a Graph)

    /**
     * @brief Node that must have been evaluated before this one, although it is not an input.
     *
     * Components cache data during their primal call and reuse it in their derivative calls
     * (a nonlinear mapping computes J in Map, a scalar function caches per-element data in
     * Gradient). This hidden state becomes an explicit edge of the graph:
     * - Pushforward / Pullback / PreparePullbackDerivative -> Map(x)
     * - PullbackDerivative -> PreparePullbackDerivative(x, c)
     * - GradientDerivative -> Gradient(y, r)
     *
     * It is not an input: it is never differentiated, only scheduled before.
     */
    NodePtr linearization;

    std::size_t id { 0 }; ///< creation index in the Graph

    [[nodiscard]] bool isField() const
    {
        return space == Space::Point || space == Space::Tangent || space == Space::Cotangent;
    }
    [[nodiscard]] bool isZero() const { return op == Op::Zero; }
    [[nodiscard]] std::string label() const; ///< e.g. "Map[mapping]"
};

/**
 * @brief Owner of the nodes. Builds nodes with hash-consing and canonicalization.
 *
 * All builders canonicalize their result, so that differentiation does not produce trivially
 * redundant expressions:
 * - scale(1, n) = n, scale(a, scale(b, n)) = scale(a*b, n), scale(a, 0) = 0
 * - sum flattens nested sums, drops zeros, and factors out a common scale
 * - linear ops pull scales out of their linear argument (J^T (a c) = a J^T c) and return zero
 *   for a zero linear argument
 */
class SOFA_SIMULATION_CORE_API Graph
{
public:
    // Leaves
    NodePtr variable(Space space, const StateList& states, const std::string& name);
    NodePtr freshVariable(Space space, const StateList& states, const std::string& prefix);
    NodePtr zero(Space space, const StateList& states);
    NodePtr constant(SReal value);

    // Structural
    NodePtr join(const sofa::type::vector<NodePtr>& pieces);
    NodePtr sum(const sofa::type::vector<NodePtr>& terms);
    NodePtr sum(const NodePtr& a, const NodePtr& b) { return sum(sofa::type::vector<NodePtr>{a, b}); }
    NodePtr scale(SReal factor, const NodePtr& input);
    NodePtr retract(const NodePtr& x, const NodePtr& t);
    NodePtr project(const NodePtr& input);

    // Mapping ops
    NodePtr map(core::BaseMapping* mapping, const NodePtr& x);
    NodePtr pushforward(core::BaseMapping* mapping, const NodePtr& x, const NodePtr& t);
    NodePtr pullback(core::BaseMapping* mapping, const NodePtr& x, const NodePtr& c);
    NodePtr preparePullbackDerivative(core::BaseMapping* mapping, const NodePtr& x, const NodePtr& c);
    NodePtr pullbackDerivative(core::BaseMapping* mapping, const NodePtr& x, const NodePtr& c, const NodePtr& t);

    // Scalar function ops
    NodePtr value(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r);
    NodePtr gradient(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r);
    NodePtr gradientDerivative(core::behavior::BaseForceField* psi, const NodePtr& y, const NodePtr& r,
                               const NodePtr& t, SReal a, SReal b);

    // Metric ops
    NodePtr metricProduct(core::behavior::BaseMass* mu, const NodePtr& y, const NodePtr& t);

    /// Rebuild @p root, replacing every node in @p substitutions by its image.
    NodePtr substitute(const NodePtr& root, const std::map<const Node*, NodePtr>& substitutions);

    [[nodiscard]] std::size_t size() const { return m_nodes.size(); }

    /// How a node is used by the nodes in use (see usage()).
    struct Usage
    {
        std::size_t nbConsumers { 0 };    ///< number of input edges coming from nodes in use
        const Node* consumer { nullptr }; ///< one of these nodes (the only one if nbConsumers == 1)
    };

    /**
     * @brief Consumers of each node, among the nodes in use.
     *
     * The graph keeps every node it has built (hash-consing), including the intermediate ones the
     * builders dropped (e.g. a + b, before it is flattened into a + b + c). A node is in use if a
     * handle outside the graph refers to it (an expression, a variable of a Context, an operator),
     * or if a node in use refers to it (as an input or as its linearization).
     */
    [[nodiscard]] std::unordered_map<const Node*, Usage> usage() const;

private:
    NodePtr make(Node&& proto);

    using Key = std::tuple<Op, Space, const void*, const void*, const void*,
                           std::vector<const Node*>, std::vector<const void*>,
                           SReal, SReal, std::string>;
    std::map<Key, NodePtr> m_nodes;
    std::size_t m_variableCounter { 0 };
};

/// Prints the DAG reachable from @p roots, one SSA-like line per node (in topological order).
SOFA_SIMULATION_CORE_API std::string toString(const sofa::type::vector<NodePtr>& roots);

/// Topological order (inputs, and optionally linearizations, first) of the DAG reachable from @p roots.
SOFA_SIMULATION_CORE_API sofa::type::vector<const Node*> topologicalOrder(
    const sofa::type::vector<NodePtr>& roots, bool followLinearizations);

/// Union of two sorted state lists.
SOFA_SIMULATION_CORE_API StateList unionOf(const StateList& a, const StateList& b);

/*****************************************************************************************
 * User-facing handles. They are cheap to copy and keep the Graph alive.
 *****************************************************************************************/

class SOFA_SIMULATION_CORE_API Expr
{
public:
    Expr() = default;
    Expr(std::shared_ptr<Graph> graph, NodePtr node) : m_graph(std::move(graph)), m_node(std::move(node)) {}

    [[nodiscard]] const NodePtr& node() const { return m_node; }
    [[nodiscard]] const std::shared_ptr<Graph>& graph() const { return m_graph; }
    [[nodiscard]] bool isNull() const { return m_node == nullptr; }
    [[nodiscard]] std::string toString() const { return expression::toString({m_node}); }

protected:
    std::shared_ptr<Graph> m_graph;
    NodePtr m_node;
};

/// Real-valued expression.
class SOFA_SIMULATION_CORE_API Scalar : public Expr
{
public:
    using Expr::Expr;
};

/// Per-state vector-valued expression (points, tangents or cotangents).
class SOFA_SIMULATION_CORE_API Field : public Expr
{
public:
    using Expr::Expr;
    [[nodiscard]] Space space() const { return m_node ? m_node->space : Space::None; }
};

/**
 * @brief Lazy linear operator, represented as an expression linear in a seed variable.
 *
 * apply(t) = output[seed := t]. This is the "linearize" of JAX: the expression captures the
 * linearization point (points, cotangents of intermediate states, ...) as non-seed inputs.
 * A null output means the zero operator.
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
    [[nodiscard]] std::string toString() const;

    /// Field obtained by applying the operator to a symbolic tangent @p t.
    [[nodiscard]] Field operator()(const Field& t) const;

private:
    std::shared_ptr<Graph> m_graph;
    NodePtr m_seed;
    NodePtr m_output;
};

// Arithmetic on handles (builds nodes, evaluates nothing)

/// Point x moved along the tangent t: x (+) t.
SOFA_SIMULATION_CORE_API Field retract(const Field& x, const Field& t);

/// Expression @p expr in which the variable @p variable is replaced by @p value.
/// Typical use: write an expression with a point variable, then make the point a function of
/// another variable (e.g. x = x0 (+) h v), so that differentiation follows the dependency.
SOFA_SIMULATION_CORE_API Field substitute(const Field& expr, const Field& variable, const Field& value);
SOFA_SIMULATION_CORE_API Scalar substitute(const Scalar& expr, const Field& variable, const Field& value);
SOFA_SIMULATION_CORE_API LinOp substitute(const LinOp& op, const Field& variable, const Field& value);

SOFA_SIMULATION_CORE_API Scalar operator+(const Scalar& a, const Scalar& b);
SOFA_SIMULATION_CORE_API Scalar operator*(SReal a, const Scalar& s);
SOFA_SIMULATION_CORE_API Field operator+(const Field& a, const Field& b);
SOFA_SIMULATION_CORE_API Field operator-(const Field& a, const Field& b);
SOFA_SIMULATION_CORE_API Field operator-(const Field& a);
SOFA_SIMULATION_CORE_API Field operator*(SReal a, const Field& f);

/// Linear combinations of operators with the same domain. Seeds are unified by substitution.
SOFA_SIMULATION_CORE_API LinOp operator+(const LinOp& a, const LinOp& b);
SOFA_SIMULATION_CORE_API LinOp operator-(const LinOp& a, const LinOp& b);
SOFA_SIMULATION_CORE_API LinOp operator-(const LinOp& a);
SOFA_SIMULATION_CORE_API LinOp operator*(SReal a, const LinOp& op);

}  // namespace sofa::simulation::expression
