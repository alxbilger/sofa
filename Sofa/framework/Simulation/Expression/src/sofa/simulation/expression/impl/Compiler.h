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

#include <sofa/simulation/expression/impl/Plan.h>
#include <sofa/core/VecId.h>

#include <functional>

namespace sofa::simulation::expression
{

struct SOFA_SIMULATION_EXPRESSION_API CompileOptions
{
    /// Is this variable a vector of the scene? Its new values are then pushed to the mapped states.
    std::function<bool(const Node*)> isSceneVariable;

    /// The vector of the scene a variable is bound to, on a state (null if it is not bound to the
    /// scene). Two variables bound to the same vector, e.g. x and position, are the same storage.
    std::function<core::VecId(const Node*, const core::behavior::BaseMechanicalState*)> sceneVectorOf;

    /// To compile the application of an operator: what does not depend on its seed is read from
    /// the linearization of the operator (see the Linearize statement), instead of being computed.
    const Node* appliedSeed { nullptr };

    /// Share the temporary vectors between the values which are not needed at the same time.
    /// Turning it off uses more memory, but makes the plans easier to read and more parallel.
    bool reuseTemporaryVectors { true };
};

/**
 * @brief Compiles statements into a Plan, in three steps:
 *
 * 1. Translation: each node of the expressions becomes a few tasks. A node is either computed
 *    into its own vector, or, if it is a sum or a call of a component adding to its output and
 *    it is used only once, added directly into the vector of the node using it. See
 *    Compiler.cpp: the translation of each kind of node is one case of a switch.
 * 2. Reuse of the temporary vectors (optional).
 * 3. Dependencies: the order between the tasks (see Dependencies.h).
 */
SOFA_SIMULATION_EXPRESSION_API Plan compile(const Statements& statements, const CompileOptions& options);

}  // namespace sofa::simulation::expression
