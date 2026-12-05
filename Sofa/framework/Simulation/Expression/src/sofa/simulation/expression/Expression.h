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

#include <sofa/simulation/expression/impl/Graph.h>

/**
 * @file Expression.h
 * @brief Expressions: what users manipulate (Scalar, Field, LinearOperator) and how to combine them.
 * Building an expression evaluates nothing. Their nodes are in impl/Graph.h.
 */
namespace sofa::simulation::expression
{

/*****************************************************************************************
 * Handles: what users manipulate. Cheap to copy; they keep their Graph alive.
 *****************************************************************************************/

class SOFA_SIMULATION_EXPRESSION_API Expression
{
public:
    Expression() = default;
    Expression(std::shared_ptr<Graph> graph, NodePtr node) : m_graph(std::move(graph)), m_node(std::move(node)) {}

    [[nodiscard]] const NodePtr& node() const { return m_node; }
    [[nodiscard]] const std::shared_ptr<Graph>& graph() const { return m_graph; }
    [[nodiscard]] bool isNull() const { return m_node == nullptr; }

protected:
    std::shared_ptr<Graph> m_graph;
    NodePtr m_node;
};

/// A real number, e.g. an energy.
class SOFA_SIMULATION_EXPRESSION_API Scalar : public Expression
{
public:
    using Expression::Expression;
};

/// A point, tangent or cotangent field: one vector per state.
class SOFA_SIMULATION_EXPRESSION_API Field : public Expression
{
public:
    using Expression::Expression;
    [[nodiscard]] Space space() const { return m_node->space; }
};

/**
 * @brief A linear operator, e.g. a Hessian. It is an expression linear in a variable, its
 * seed: applying the operator to t replaces the seed by t. A null output is the zero operator.
 */
class SOFA_SIMULATION_EXPRESSION_API LinearOperator
{
public:
    LinearOperator() = default;
    LinearOperator(std::shared_ptr<Graph> graph, NodePtr seed, NodePtr output)
        : m_graph(std::move(graph)), m_seed(std::move(seed)), m_output(std::move(output)) {}

    [[nodiscard]] const NodePtr& seed() const { return m_seed; }
    [[nodiscard]] const NodePtr& output() const { return m_output; }
    [[nodiscard]] const std::shared_ptr<Graph>& graph() const { return m_graph; }
    [[nodiscard]] bool isZero() const { return m_output == nullptr || m_output->isZero(); }

    /// The operator applied to @p tangent.
    [[nodiscard]] Field operator()(const Field& tangent) const;

private:
    std::shared_ptr<Graph> m_graph;
    NodePtr m_seed;
    NodePtr m_output;
};

SOFA_SIMULATION_EXPRESSION_API Scalar operator+(const Scalar& first, const Scalar& second);
SOFA_SIMULATION_EXPRESSION_API Scalar operator*(SReal factor, const Scalar& scalar);

SOFA_SIMULATION_EXPRESSION_API Field operator+(const Field& first, const Field& second);
SOFA_SIMULATION_EXPRESSION_API Field operator-(const Field& first, const Field& second);
SOFA_SIMULATION_EXPRESSION_API Field operator-(const Field& field);
SOFA_SIMULATION_EXPRESSION_API Field operator*(SReal factor, const Field& field);

SOFA_SIMULATION_EXPRESSION_API LinearOperator operator+(const LinearOperator& first, const LinearOperator& second);
SOFA_SIMULATION_EXPRESSION_API LinearOperator operator-(const LinearOperator& first, const LinearOperator& second);
SOFA_SIMULATION_EXPRESSION_API LinearOperator operator-(const LinearOperator& linearOperator);
SOFA_SIMULATION_EXPRESSION_API LinearOperator operator*(SReal factor, const LinearOperator& linearOperator);

/// The point moved along the tangent: x (+) t.
SOFA_SIMULATION_EXPRESSION_API Field retract(const Field& point, const Field& tangent);

/// |u|^2, for a tangent or a cotangent field.
SOFA_SIMULATION_EXPRESSION_API Scalar squaredNorm(const Field& field);

/// <c, t>: a cotangent applied to a tangent, e.g. a force and a displacement give a work. The
/// order of the arguments does not matter.
SOFA_SIMULATION_EXPRESSION_API Scalar dot(const Field& cotangent, const Field& tangent);

/**
 * @brief @p expression in which the sub-expression @p replaced is replaced by @p replacement.
 *
 * Typical use: write an expression at a point x, then make x a function of another variable
 * (x = x0 (+) h v), so that differentiating with respect to v follows the dependency.
 */
SOFA_SIMULATION_EXPRESSION_API Field substitute(const Field& expression, const Field& replaced, const Field& replacement);
SOFA_SIMULATION_EXPRESSION_API Scalar substitute(const Scalar& expression, const Field& replaced, const Field& replacement);
SOFA_SIMULATION_EXPRESSION_API LinearOperator substitute(const LinearOperator& linearOperator, const Field& replaced,
                                                         const Field& replacement);

}  // namespace sofa::simulation::expression
