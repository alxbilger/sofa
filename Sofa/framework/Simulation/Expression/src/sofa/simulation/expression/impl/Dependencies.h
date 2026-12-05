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

#include <sofa/simulation/expression/impl/Compiler.h>

namespace sofa::simulation::expression
{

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
SOFA_SIMULATION_EXPRESSION_API sofa::type::vector<sofa::type::vector<int>> dependenciesOf(const Plan& plan,
                                                                                    const CompileOptions& options);

}  // namespace sofa::simulation::expression
