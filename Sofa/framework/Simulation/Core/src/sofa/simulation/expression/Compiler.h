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

#include <sofa/simulation/expression/Plan.h>
#include <sofa/core/VecId.h>

#include <functional>

namespace sofa::simulation::expression
{

struct SOFA_SIMULATION_CORE_API CompileOptions
{
    /// Variables bound to the scene: a new value is pushed to the mapped states.
    std::function<bool(const Node*)> isSceneVariable;

    /// To compile the application of an operator: what does not depend on its seed is imported
    /// from its linearization (see the Linearize statement) instead of being computed.
    const Node* appliedSeed { nullptr };

    /// The vector of the scene a variable is bound to, on a state (null if it is not bound to the
    /// scene). Two variables bound to the same vector, e.g. x and position, are the same storage:
    /// used for the dependencies between the instructions.
    std::function<core::VecId(const Node*, const core::behavior::BaseMechanicalState*)> sceneVectorOf;
};

/**
 * @brief Compiles statements into a Plan.
 *
 * 1. Emission: each node needed by the statements becomes a few instructions, in the order of
 *    the statements. A node is computed once, until an assignment changes one of its inputs.
 *    Linear combinations (sums and scales) are flattened, and the component methods which add
 *    to their output (addForce, addDForce, addMDx, applyJT, applyDJT) add directly into the
 *    vector of the combination, with their factor, instead of using a vector of their own.
 * 2. Linearizations: before a call using the hidden state of a component (applyJ, addDForce...),
 *    the call preparing this state (apply, addForce...) is repeated if another call of the same
 *    component happened in between.
 * 3. Copies: a value copied into a vector, and not used afterwards, is computed in that vector.
 * 4. Allocation: each temporary vector gets, on each of its states, the first vector of the
 *    state which is free during its life time.
 * 5. Dependencies: the order between the instructions (see dependenciesOf).
 */
SOFA_SIMULATION_CORE_API Plan compile(const Statements& statements, const CompileOptions& options);

/**
 * @brief The order between the instructions of a plan: for each instruction, the instructions
 * which must be finished before it starts. Called by compile().
 *
 * An instruction reads and writes resources:
 * - a vector, on each of its states: the storage, not the name. Two temporaries sharing a vector
 *   of the pool, or two variables bound to the same vector of the scene, are the same resource;
 *   the vectors of a join are its pieces;
 * - a scalar;
 * - a component: its calls keep the order of the plan, since a component can keep a hidden state
 *   from one call to the next (e.g. addForce prepares addDForce);
 * - the mappings of the scene, written when a variable of the scene is pushed to the mapped
 *   states (Propagate).
 * Methods adding to their output (addForce, addDForce, addMDx, applyJT, applyDJT, and the
 * projection) read and write it. Instruction B waits for an earlier instruction A if
 * - A writes a resource that B reads (B needs the result of A),
 * - A reads a resource that B writes (B must not overwrite it before A read it),
 * - both write the same resource (the last value is B's; for additions, the order of the sum is
 *   the one of the plan, so that the results do not change).
 * Only the direct dependencies are kept: if B waits for A and C waits for B, C does not list A.
 * The bookkeeping instructions (Written) are not tasks: they have no dependency.
 */
SOFA_SIMULATION_CORE_API sofa::type::vector<sofa::type::vector<int>> dependenciesOf(const Plan& plan,
                                                                                    const CompileOptions& options);

}  // namespace sofa::simulation::expression
