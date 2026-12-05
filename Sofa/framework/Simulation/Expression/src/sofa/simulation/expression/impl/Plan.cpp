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
#include <sofa/simulation/expression/impl/Plan.h>

namespace sofa::simulation::expression
{

bool Instruction::isComponentCall() const
{
    switch (kind)
    {
        case Kind::Clear: case Kind::VOp: case Kind::Written:
        case Kind::SquaredNorm: case Kind::Dot: case Kind::SetScalar: case Kind::AddScalar:
            return false;
        default:
            return true;
    }
}

sofa::type::vector<int> Instruction::vectors() const
{
    switch (kind)
    {
        case Kind::SetScalar: case Kind::AddScalar:
            return {};
        case Kind::Energy: case Kind::SquaredNorm:
            return { a };
        case Kind::Dot:
            return { a, b };
        default:
        {
            sofa::type::vector<int> result;
            for (const int v : { out, a, b, c })
                if (v >= 0) result.push_back(v);
            return result;
        }
    }
}

}  // namespace sofa::simulation::expression
