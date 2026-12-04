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

/**
 * @file Expressions.h
 * @brief Expression library: lazy expressions over the mapping graph, their derivatives, their
 * evaluation and the solution of linear systems. See README.md in this directory.
 *
 * Four layers:
 * 1. Expression.h, Context.h: build a symbolic expression (DAG) of component calls.
 * 2. Rules.h, Differentiation.h: transform expressions into their derivatives (grad, jvp, vjp).
 * 3. Program.h: lower expressions to component method calls and evaluate them on demand.
 * 4. LinearSystem.h: solve A u = b with any SOFA LinearSolver, A being a lazy operator.
 *
 * @code
 * expression::Context ctx(mappingGraph);
 * auto x = ctx.point();                     // bound to vec_id::position
 * auto f = ctx.cotangent("f");              // bound to vec_id::force
 * auto E = ctx.potential(x);                // nothing evaluated
 * auto g = expression::grad(E, x);          // cotangent field (forces are -g)
 * auto H = expression::grad(g, x);          // lazy linear operator (stiffness is -H)
 *
 * expression::Program program(ctx);
 * program.assign(f, -g);                    // evaluates the maps, the gradients, the pullbacks
 *
 * auto dx = ctx.newTangent("dx");
 * expression::LinearSystem system(program, H, linearSolver);
 * system.assemble();                        // whatever the solver: assembled or matrix-free
 * system.solve(-g, dx);                     // Newton step
 * program.assign(x, expression::retract(x, dx));
 * @endcode
 */
#include <sofa/simulation/expression/Expression.h>
#include <sofa/simulation/expression/Formula.h>
#include <sofa/simulation/expression/Rules.h>
#include <sofa/simulation/expression/Differentiation.h>
#include <sofa/simulation/expression/Context.h>
#include <sofa/simulation/expression/Program.h>
#include <sofa/simulation/expression/LinearSystem.h>
