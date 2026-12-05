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
#include <sofa/simulation/expression/Statement.h>

#include <stdexcept>

namespace sofa::simulation::expression
{

Statement assign(const Field& variable, const Field& value)
{
    if (variable.node()->operation != Operation::Variable)
    {
        throw std::invalid_argument("expression: only a variable can be assigned, not " + variable.node()->label());
    }
    if (variable.space() != value.space())
    {
        throw std::invalid_argument("expression: '" + variable.node()->name + "' is assigned a value of another space");
    }
    return { Statement::Kind::Assign, variable.node(), value.node() };
}

Statement evaluate(const Scalar& scalar)
{
    return { Statement::Kind::Evaluate, nullptr, scalar.node() };
}

Statement linearize(const LinearOperator& linearOperator)
{
    if (linearOperator.isZero())
    {
        throw std::invalid_argument("expression: linearization of the zero operator");
    }
    return { Statement::Kind::Linearize, linearOperator.seed(), linearOperator.output() };
}

}  // namespace sofa::simulation::expression
