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

/**
 * @file Statement.h
 * @brief What a Program runs: statements (assign, evaluate, linearize).
 */
namespace sofa::simulation::expression
{

/// One thing to compute.
struct SOFA_SIMULATION_EXPRESSION_API Statement
{
    enum class Kind
    {
        Assign,    ///< target <- value
        Evaluate,  ///< compute the scalar value
        Linearize  ///< prepare the application of the operator (target: seed, value: output)
    };
    Kind kind;
    NodePtr target;
    NodePtr value;
};
using Statements = sofa::type::vector<Statement>;

/// variable <- value. The variable must have been created by the Context.
SOFA_SIMULATION_EXPRESSION_API Statement assign(const Field& variable, const Field& value);

/// Computes the scalar. Read its value with Program::value.
SOFA_SIMULATION_EXPRESSION_API Statement evaluate(const Scalar& scalar);

/**
 * @brief Prepares the application of an operator: calls the components at the point where the
 * operator is linearized (e.g. addForce before addDForce), and keeps the vectors that its
 * application reads. Program::apply and LinearSystem then reuse this linearization.
 */
SOFA_SIMULATION_EXPRESSION_API Statement linearize(const LinearOperator& linearOperator);

}  // namespace sofa::simulation::expression
