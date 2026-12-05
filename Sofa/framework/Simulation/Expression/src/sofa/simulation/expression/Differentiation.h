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
 * Both sweeps are generic: they only walk the DAG and call jvpRule / vjpRule. Sub-expressions
 * which do not depend on the differentiation variable are not differentiated (pruning), which
 * is how grad(g, r) only keeps rate-dependent terms.
 */
namespace sofa::simulation::expression
{

/// What to do when a derivative requires a rule that does not exist.
enum class MissingRulePolicy
{
    Throw,   ///< throw MissingRuleError (default: never silently wrong)
    Neglect  ///< treat the term as zero, and report it in DiffOptions::neglectedTerms
};

struct SOFA_SIMULATION_EXPRESSION_API DiffOptions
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
 * @param wrt a Variable
 * @return cotangent field on the states of @p wrt
 */
SOFA_SIMULATION_EXPRESSION_API Field grad(const Scalar& s, const Field& wrt, const DiffOptions& options = {});

/**
 * @brief Jacobian of a field expression, as a lazy linear operator (forward mode).
 * @param wrt a Variable
 * @return the operator dt -> (d f / d wrt) dt
 */
SOFA_SIMULATION_EXPRESSION_API LinearOperator grad(const Field& f, const Field& wrt, const DiffOptions& options = {});

/// Jacobian-vector product (d f / d wrt) t (forward mode).
SOFA_SIMULATION_EXPRESSION_API Field jvp(const Field& f, const Field& wrt, const Field& t, const DiffOptions& options = {});

/// Vector-Jacobian product c^T (d f / d wrt) (reverse mode).
SOFA_SIMULATION_EXPRESSION_API Field vjp(const Field& f, const Field& wrt, const Field& c, const DiffOptions& options = {});

/// Adjoint of a linear operator. The seed of the result is a fresh variable.
SOFA_SIMULATION_EXPRESSION_API LinearOperator transpose(const LinearOperator& linearOperator, const DiffOptions& options = {});

}  // namespace sofa::simulation::expression
