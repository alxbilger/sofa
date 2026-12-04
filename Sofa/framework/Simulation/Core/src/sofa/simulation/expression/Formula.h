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

#include <functional>
#include <set>
#include <unordered_map>

namespace sofa::simulation::expression
{

/**
 * @brief Human-readable formula of an expression, in mathematical notation.
 *
 * Four views of the same DAG exist:
 * - formula():                  what is computed, for humans (this file)
 * - Program::executionPlan():   how it is computed, for humans: steps and atomic operations
 * - Expr::toString():           what is computed, node by node (the IR, for debugging the library)
 * - Program::describe():        how it is computed, task by task (for debugging the library)
 *
 * Example, for X --phi--> Y with scalar functions psi1 on X and psi2 on Y:
 * @code
 * H(dx) = hess psi1(x) dx + J_phi(x)^T hess psi2(y) dx_y + dJ_phi(x)^T[g_psi2] dx
 *   where
 *     y      = phi(x)
 *     dx_y   = J_phi(x) dx
 *     g_psi2 = grad psi2(y)
 * @endcode
 *
 * Notation (ASCII, to be printable in any log):
 * | node                         | printed as                                  |
 * |------------------------------|---------------------------------------------|
 * | Map(x)                       | phi(x)                                      |
 * | Pushforward(x, t)            | J_phi(x) t                                  |
 * | Pullback(x, c)               | J_phi(x)^T c                                |
 * | PullbackDerivative(x, c, t)  | dJ_phi(x)^T[c] t     (derivative of J^T c)  |
 * | Value(y, r)                  | psi(y) or psi(y; r)                         |
 * | Gradient(y, r)               | grad psi(y) or grad psi(y; r)               |
 * | GradientDerivative<1,0>(t)   | hess psi(y) t        (d grad / dy)          |
 * | GradientDerivative<0,1>(t)   | d_r grad psi(y; r) t                        |
 * | MetricProduct(y, t)          | M_mu(y) t                                   |
 * | Retract(x, t)                | x (+) t                                     |
 * | Project(u)                   | P u                                         |
 * | Join(a, b)                   | join(a, b)           (fields on different states) |
 *
 * Sub-expressions are named in the "where" clause:
 * - the point of a mapped state is named after the state (y = phi(x)),
 * - a tangent pushed to a mapped state is named after the tangent and the state (dx_y),
 * - any other sub-expression used more than once gets a name: g_psi2 for the gradient of psi2,
 *   otherwise p1, t1, c1, s1 for a point, a tangent, a cotangent or a scalar.
 * The zero rate of a potential without rate is omitted.
 */
SOFA_SIMULATION_CORE_API std::string formula(const Scalar& s, const std::string& name = "E");
SOFA_SIMULATION_CORE_API std::string formula(const Field& f, const std::string& name = "f");

/// Formula of the application of the operator to its seed: "A(dx) = ...".
SOFA_SIMULATION_CORE_API std::string formula(const LinOp& op, const std::string& name = "A");

/**
 * @brief Readable names and one-level formulas of the nodes of a DAG.
 *
 * Shared by formula() and Program::executionPlan(), so that both views use the same names.
 * With Naming::Shared, only the sub-expressions worth a name are named (see formula()). With
 * Naming::All, every computed node is named (each one is a vector of the execution).
 */
class SOFA_SIMULATION_CORE_API FormulaWriter
{
public:
    enum class Naming { Shared, All };

    /// @param inlined nodes never named (printed inline), e.g. those without a vector of their own
    FormulaWriter(const NodePtr& root, Naming naming, const std::string& rootName = {},
                  std::function<bool(const Node*)> inlined = {});

    /// Name of a node, or nullptr if it is printed inline.
    [[nodiscard]] const std::string* nameOf(const Node* n) const;

    /// Formula of a node, its inputs being referred to by their names (or inline).
    [[nodiscard]] std::string definition(const Node& n);

    /// Named nodes other than the root, in dependency order.
    [[nodiscard]] const sofa::type::vector<const Node*>& definitions() const { return m_definitions; }

    /// "lhs = formula of the root", followed by the "where" clause.
    [[nodiscard]] std::string print(const std::string& lhs);

    /// Name of a component for printing (its name, or its class name if it has none).
    static std::string componentName(const core::objectmodel::Base* component);

    /// Name of a variable for printing ("dx#0" -> "dx").
    static std::string variableName(const Node& variable);

    /// Number formatted for printing.
    static std::string number(SReal value);

private:
    /// Sum < scalar product < application of a linear operator (right-associative) < atom
    enum Precedence { Sum = 1, Product = 2, Application = 3, Atom = 4 };

    void nameIfNeeded(const Node& n);
    std::string unique(std::string name);
    std::string ref(const NodePtr& input, Precedence minPrecedence);
    std::string arguments(const Node& n);
    std::pair<std::string, Precedence> expression(const Node& n);

    const Node* m_root;
    Naming m_naming;
    std::function<bool(const Node*)> m_inlined;
    std::unordered_map<const Node*, int> m_uses;
    std::unordered_map<const Node*, std::string> m_names;
    std::set<std::string> m_used;
    sofa::type::vector<const Node*> m_definitions;
    std::unordered_map<std::string, int> m_counters; ///< per name prefix
};

}  // namespace sofa::simulation::expression
