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
 * @file Differentiation.h
 * @brief Symbolic differentiation: expression -> expression. Nothing is evaluated.
 *
 * Both sweeps are generic: they only walk the graph and call forwardRule / reverseRule (impl/Rules.h). Sub-expressions
 * which do not depend on the differentiation variable are not differentiated (pruning), which
 * is how gradient(g, r) only keeps rate-dependent terms.
 */
namespace sofa::simulation::expression
{

/// What to do when a derivative requires a rule that does not exist.
enum class MissingRulePolicy
{
    Throw,   ///< throw MissingRuleError (default: never silently wrong)
    Neglect  ///< treat the term as zero, and report it in DifferentiationOptions::neglectedTerms
};

/// How to differentiate.
struct SOFA_SIMULATION_EXPRESSION_API DifferentiationOptions
{
    MissingRulePolicy missingRulePolicy { MissingRulePolicy::Throw };

    /// If not null, receives a description of every neglected term.
    sofa::type::vector<std::string>* neglectedTerms { nullptr };
};

class SOFA_SIMULATION_EXPRESSION_API MissingRuleError : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

/**
 * @brief Gradient of a scalar expression (reverse mode, seed 1).
 * @param variable the variable of differentiation
 * @return a cotangent field on the states of @p variable
 */
SOFA_SIMULATION_EXPRESSION_API Field gradient(const Scalar& scalar, const Field& variable,
                                              const DifferentiationOptions& options = {});

/**
 * @brief Jacobian of a field expression, as a linear operator (forward mode). The Jacobian of a
 * gradient is a Hessian.
 * @param variable the variable of differentiation
 * @return the operator t -> (d field / d variable) t
 */
SOFA_SIMULATION_EXPRESSION_API LinearOperator gradient(const Field& field, const Field& variable,
                                                       const DifferentiationOptions& options = {});

/// (d field / d variable) t, in forward mode.
SOFA_SIMULATION_EXPRESSION_API Field jacobianVectorProduct(const Field& field, const Field& variable, const Field& tangent,
                                                           const DifferentiationOptions& options = {});

/// c^T (d field / d variable), in reverse mode.
SOFA_SIMULATION_EXPRESSION_API Field vectorJacobianProduct(const Field& field, const Field& variable, const Field& cotangent,
                                                           const DifferentiationOptions& options = {});

/// The adjoint of a linear operator. The seed of the result is a new variable.
SOFA_SIMULATION_EXPRESSION_API LinearOperator transpose(const LinearOperator& linearOperator,
                                                        const DifferentiationOptions& options = {});

}  // namespace sofa::simulation::expression
