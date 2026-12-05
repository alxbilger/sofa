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
#include <sofa/simulation/expression/impl/VectorStore.h>
#include <sofa/simulation/expression/impl/Graph.h>

#include <sofa/core/behavior/BaseMechanicalState.h>

namespace sofa::simulation::expression
{

VectorStore::VectorStore(const Context& context, core::MechanicalParams& mechanicalParams)
    : m_context(context)
    , m_mechanicalParams(mechanicalParams)
{
}

VectorStore::~VectorStore()
{
    for (const auto& [state, vector] : m_allocatedVectors)
    {
        if (vector.getType() == core::V_COORD)
        {
            state->vFree(&m_mechanicalParams, core::VecCoordId(vector));
        }
        else
        {
            state->vFree(&m_mechanicalParams, core::VecDerivId(vector));
        }
    }
}

VectorStore::VectorsOfAVariable VectorStore::vectorsOf(const Node& variable)
{
    if (const auto binding = bindingOf(variable))
    {
        return *binding;
    }

    // a variable owned by the program: allocated at its first use, zero
    const auto [owned, isNew] = m_ownedVariables.insert({ &variable, {} });
    if (isNew)
    {
        const bool isPoint = variable.space == Space::Point;
        for (auto* state : variable.states)
        {
            const core::VecId vector = newVector(state, isPoint);
            state->resetVec(&m_mechanicalParams, vector);

            if (isPoint)
            {
                owned->second.positions.setId(state, core::VecCoordId(vector));
            }
            else
            {
                owned->second.derivatives.setId(state, core::VecDerivId(vector));
            }
        }
    }
    return owned->second;
}

std::optional<VectorStore::VectorsOfAVariable> VectorStore::bindingOf(const Node& variable) const
{
    const auto bound = m_boundVariables.find(&variable);
    if (bound != m_boundVariables.end())
    {
        return bound->second;
    }

    const auto inTheScene = m_context.bindings().find(&variable);
    if (inTheScene != m_context.bindings().end())
    {
        return VectorsOfAVariable { inTheScene->second.positions, inTheScene->second.derivatives, true };
    }

    return std::nullopt;
}

void VectorStore::bind(const Node& variable, core::MultiVecDerivId derivatives)
{
    m_boundVariables[&variable] = { {}, derivatives, false };
}

core::VecId VectorStore::temporaryVector(core::behavior::BaseMechanicalState* state, bool isPoint, int slot)
{
    auto& vectorsOfTheState = m_temporaryVectors[{ state, isPoint }];
    while (vectorsOfTheState.size() <= static_cast<std::size_t>(slot))
    {
        vectorsOfTheState.push_back(newVector(state, isPoint));
    }
    return vectorsOfTheState[slot];
}

core::VecId VectorStore::newVector(core::behavior::BaseMechanicalState* state, bool isPoint)
{
    core::VecId vector;
    if (isPoint)
    {
        core::VecCoordId id(core::VecCoordId::V_FIRST_DYNAMIC_INDEX);
        state->vAvail(&m_mechanicalParams, id);
        state->vAlloc(&m_mechanicalParams, id);
        vector = id;
    }
    else
    {
        core::VecDerivId id(core::VecDerivId::V_FIRST_DYNAMIC_INDEX);
        state->vAvail(&m_mechanicalParams, id);
        state->vAlloc(&m_mechanicalParams, id);
        vector = id;
    }

    m_allocatedVectors.push_back({ state, vector });
    return vector;
}

}  // namespace sofa::simulation::expression
