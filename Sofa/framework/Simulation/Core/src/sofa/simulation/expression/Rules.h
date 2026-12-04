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

#include <stdexcept>

/**
 * @file Rules.h
 * @brief Differentiation rules of the IR ops: the only place where calculus is encoded.
 *
 * Rule table (x: point, t: tangent, c: cotangent, r: rate, J = dphi/dx, g = generalized
 * gradient of psi). "-" means no rule: asking for it is an error (or a neglected term).
 *
 * | op                          | forward (JVP)                               | reverse (VJP)                         |
 * |-----------------------------|---------------------------------------------|---------------------------------------|
 * | Retract(x, t)               | dx + dt  (identity differential)            | x <- ct, t <- ct                      |
 * | Project(u)                  | Project(du)                                 | u <- Project(ct)  (P symmetric)       |
 * | Map(x)                      | Pushforward(x, dx)                          | x <- Pullback(x, ct)                  |
 * | Pushforward(x, t)           | Pushforward(x, dt) ; wrt x: -               | t <- Pullback(x, ct) ; x: -           |
 * | Pullback(x, c)              | Pullback(x, dc) + PullbackDerivative(x,c,dx)| c <- Pushforward(x, ct)               |
 * |                             |                                             | x <- PullbackDerivative(x, c, ct) (*) |
 * | PullbackDerivative(x, c, t) | PbD(x, c, dt) + PbD(x, dc, t) ; wrt x: -    | t <- PbD(x, c, ct) (*) ; x, c: -      |
 * | Value(y, r)                 | -  (would need a dot product op)            | y <- s Gradient(y, r) ; r <- 0        |
 * | Gradient(y, r)              | GD<1,0>(dy) + GD<0,1>(dr)                   | y <- GD<1,0>(ct), r <- GD<0,1>(ct) (*)|
 * | GradientDerivative<a,b>(t)  | GD<a,b>(dt) ; wrt y, r: -  (third order)    | t <- GD<a,b>(ct) (*) ; y, r: -        |
 * | MetricProduct(y, t)         | MP(y, dt) ; wrt y: -                        | t <- MP(y, ct) (symmetric) ; y: -     |
 *
 * (*) uses the symmetry of a second derivative. For GradientDerivative with b != 0, this is an
 * assumption on the component (dg/dr symmetric), to be exposed as a component trait later.
 *
 * Extending the system (e.g. derivatives with respect to component parameters) means adding a
 * Variable for the parameter, the corresponding primitive ops, and their rows in this table.
 */
namespace sofa::simulation::expression
{

/// What to do when a derivative requires a rule that does not exist.
enum class MissingRulePolicy
{
    Throw,   ///< throw MissingRuleError (default: never silently wrong)
    Neglect  ///< treat the term as zero, and report it in DiffOptions::neglectedTerms
};

struct SOFA_SIMULATION_CORE_API DiffOptions
{
    MissingRulePolicy missingRulePolicy { MissingRulePolicy::Throw };

    /// If not null, receives a description of every neglected term.
    sofa::type::vector<std::string>* neglectedTerms { nullptr };
};

class SOFA_SIMULATION_CORE_API MissingRuleError : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

/// Tangent space associated to the space of a value: Point -> Tangent, otherwise unchanged.
SOFA_SIMULATION_CORE_API Space tangentSpaceOf(Space space);

/**
 * @brief Forward-mode rule.
 * @param dInputs tangents of the inputs of @p node, nullptr meaning zero (input independent of
 *                the differentiation variable)
 * @return tangent of the output of @p node, nullptr meaning zero
 */
SOFA_SIMULATION_CORE_API NodePtr jvpRule(Graph& graph, const Node& node,
                                         const sofa::type::vector<NodePtr>& dInputs,
                                         const DiffOptions& options);

/// Contribution of a reverse-mode rule to the cotangent of one input.
struct SOFA_SIMULATION_CORE_API VjpContribution
{
    NodePtr value;                 ///< nullptr: zero contribution
    const char* missing { nullptr }; ///< not null: no rule exists for this input (reason)
};

/**
 * @brief Reverse-mode rule.
 * @param dOutput cotangent of the output of @p node
 * @return one contribution per input of @p node
 */
SOFA_SIMULATION_CORE_API sofa::type::vector<VjpContribution> vjpRule(Graph& graph, const Node& node,
                                                                     const NodePtr& dOutput);

/// Applies the policy of @p options to a missing rule. Throws with MissingRulePolicy::Throw.
SOFA_SIMULATION_CORE_API void handleMissingRule(const Node& node, const std::string& reason,
                                                const DiffOptions& options);

}  // namespace sofa::simulation::expression
