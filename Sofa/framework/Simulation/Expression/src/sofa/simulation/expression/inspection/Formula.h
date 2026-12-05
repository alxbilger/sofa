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
 * formula() shows what is computed. toString(program.plan(...)) shows how: the list of the
 * component calls and vector operations.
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
 * | SquaredNorm(u)               | |u|^2                                       |
 * | Dot(c, t)                    | <c, t>                                      |
 * | Join(a, b)                   | join(a, b)           (fields on different states) |
 *
 * Sub-expressions are named in the "where" clause:
 * - the point of a mapped state is named after the state (y = phi(x)),
 * - a tangent pushed to a mapped state is named after the tangent and the state (dx_y),
 * - any other sub-expression used more than once gets a name: g_psi2 for the gradient of psi2,
 *   otherwise p1, t1, c1, s1 for a point, a tangent, a cotangent or a scalar.
 * The zero rate of a potential without rate is omitted.
 */
SOFA_SIMULATION_EXPRESSION_API std::string formula(const Scalar& scalar, const std::string& name = "E");
SOFA_SIMULATION_EXPRESSION_API std::string formula(const Field& field, const std::string& name = "f");

/// Formula of the application of the operator to its seed: "A(dx) = ...".
SOFA_SIMULATION_EXPRESSION_API std::string formula(const LinearOperator& linearOperator, const std::string& name = "A");

/**
 * @brief Readable names and one-level formulas of the nodes of expressions.
 *
 * Used by formula() and by the printing of plans, so that both use the same names. With
 * Naming::Shared, only the sub-expressions worth a name are named (see formula()). With
 * Naming::All, every computed node is named (each one is a vector of a plan).
 */
class SOFA_SIMULATION_EXPRESSION_API FormulaWriter
{
public:
    enum class Naming { Shared, All };

    /// @param isNeverNamed the nodes it accepts are always printed inline
    FormulaWriter(const sofa::type::vector<NodePtr>& roots, Naming naming,
                  std::function<bool(const Node*)> isNeverNamed = {});

    /// "leftHandSide = formula of the root", followed by the "where" clause of the names it uses.
    [[nodiscard]] std::string print(const Node& root, const std::string& leftHandSide, const std::string& equals = " = ");

    /// Name of a node, or nullptr if it is printed inline.
    [[nodiscard]] const std::string* nameOf(const Node* node) const;

    /// Name of a node, or its formula if it has no name.
    [[nodiscard]] std::string nameOrFormula(const Node& node);

    /// Formula of a node, its inputs being referred to by their names (or inline).
    [[nodiscard]] std::string definition(const Node& node);

    /// Name of a component for printing (its name, or its class name if it has none).
    static std::string componentName(const core::objectmodel::Base* component);

    /// Name of a variable for printing ("dx#0" -> "dx").
    static std::string variableName(const Node& variable);

    /// Number formatted for printing.
    static std::string number(SReal value);

private:
    /// How tightly a formula binds: a sum < a scalar product < the application of a linear
    /// operator (right-associative) < an atom. Decides the parentheses.
    enum Precedence { Sum = 1, Product = 2, Application = 3, Atom = 4 };

    struct Formula
    {
        std::string text;
        Precedence precedence;
    };

    Formula formulaOf(const Node& node);
    std::string inputText(const NodePtr& input, Precedence minimumPrecedence);
    std::string pointAndRate(const Node& node);

    void giveANameIfNeeded(const Node& node);
    std::string nameAfterTheSpace(const Node& node);
    std::string uniqueName(std::string name);

    Naming m_naming;
    std::function<bool(const Node*)> m_isNeverNamed;
    std::unordered_map<const Node*, int> m_numberOfUses;
    std::unordered_map<const Node*, std::string> m_names;
    std::set<std::string> m_usedNames;
    std::unordered_map<std::string, int> m_numberOfNamesWithPrefix;
};

}  // namespace sofa::simulation::expression
