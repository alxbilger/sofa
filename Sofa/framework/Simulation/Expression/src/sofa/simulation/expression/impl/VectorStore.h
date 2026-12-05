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

#include <sofa/simulation/expression/Context.h>
#include <sofa/core/MechanicalParams.h>
#include <sofa/core/MultiVecId.h>

#include <map>
#include <optional>

namespace sofa::simulation::expression
{

/**
 * @brief The vectors used by a Program, on the mechanical states.
 *
 * - The vectors of the variables: a variable is bound to vectors given from outside (the vectors
 *   of the scene, or the vectors given to Program::apply), or owns vectors allocated here.
 * - The temporary vectors of the plans: on each state, a list of vectors shared by all the plans
 *   (a plan refers to them by their position in the list, its "slot").
 * - The kept vectors of the plans: allocated for one plan only.
 *
 * All the allocated vectors are freed with the store.
 */
class SOFA_SIMULATION_EXPRESSION_API VectorStore
{
public:
    /// The vectors of a variable: the vector of positions, or the vector of derivatives, depending on its space.
    struct VectorsOfAVariable
    {
        core::MultiVecCoordId positions;
        core::MultiVecDerivId derivatives;
        bool isInTheScene { false }; ///< a vector of the scene: its new values are pushed to the mapped states
    };

    VectorStore(const Context& context, core::MechanicalParams& mechanicalParams);
    ~VectorStore();

    VectorStore(const VectorStore&) = delete;
    VectorStore& operator=(const VectorStore&) = delete;

    /// The vectors of the variable. A variable which is not bound gets its own vectors, zero at first.
    VectorsOfAVariable vectorsOf(const Node& variable);

    /// The vectors the variable is bound to (vectors of the scene, or given to apply), if it is bound.
    [[nodiscard]] std::optional<VectorsOfAVariable> bindingOf(const Node& variable) const;

    /// Binds the variable to a vector given from outside (the seed and the output of Program::apply).
    void bind(const Node& variable, core::MultiVecDerivId derivatives);

    /// The temporary vector at this position in the list of the state, allocated if needed.
    core::VecId temporaryVector(core::behavior::BaseMechanicalState* state, bool isPoint, int slot);

    /// A new vector of the state, freed with the store.
    core::VecId newVector(core::behavior::BaseMechanicalState* state, bool isPoint);

private:
    const Context& m_context;
    core::MechanicalParams& m_mechanicalParams;

    std::map<const Node*, VectorsOfAVariable> m_boundVariables;
    std::map<const Node*, VectorsOfAVariable> m_ownedVariables;
    std::map<std::pair<core::behavior::BaseMechanicalState*, bool>, sofa::type::vector<core::VecId>> m_temporaryVectors;
    sofa::type::vector<std::pair<core::behavior::BaseMechanicalState*, core::VecId>> m_allocatedVectors;
};

}  // namespace sofa::simulation::expression
