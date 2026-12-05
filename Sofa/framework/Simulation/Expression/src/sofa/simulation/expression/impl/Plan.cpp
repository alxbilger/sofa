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

bool Task::callsAComponent() const
{
    switch (action)
    {
        case Action::SetToZero:
        case Action::CombineVectors:
        case Action::SquaredNorm:
        case Action::Dot:
        case Action::SetScalar:
        case Action::AddScalar:
            return false;

        default:
            return true;
    }
}

bool Task::computesAScalar() const
{
    switch (action)
    {
        case Action::GetPotentialEnergy:
        case Action::SquaredNorm:
        case Action::Dot:
        case Action::SetScalar:
        case Action::AddScalar:
            return true;

        default:
            return false;
    }
}

sofa::type::vector<int> Task::vectorsUsed() const
{
    sofa::type::vector<int> result;

    if (!computesAScalar() && output >= 0)
    {
        result.push_back(output);
    }

    const bool inputsAreScalars = action == Action::AddScalar || action == Action::SetScalar;
    if (!inputsAreScalars)
    {
        for (const int input : inputs)
        {
            if (input >= 0)
            {
                result.push_back(input);
            }
        }
    }

    return result;
}

}  // namespace sofa::simulation::expression
