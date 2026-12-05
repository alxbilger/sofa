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
 * @brief Expression library: expressions over the mapping graph, their derivatives, their
 * evaluation and the solution of linear systems. See README.md in this directory.
 *
 * 1. Expression.h, Context.h: build expressions (graphs of component calls). Nothing is computed.
 * 2. Differentiation.h: derive expressions from expressions (gradient, jacobianVectorProduct, vectorJacobianProduct).
 * 3. Statement.h, Program.h: statements, compiled into a plan of component calls, and run.
 * 4. LinearSystem.h: solve A u = b with any SOFA LinearSolver, A being an operator.
 * 5. inspection/: print what is computed (formula) and how (the plan, its tasks).
 *
 * The files of impl/ are the implementation (the nodes, the rules, the compiler): they are not
 * meant to be included by users.
 *
 * @code
 * expression::Context context(mappingGraph);
 * auto x = context.point();                       // bound to vec_id::position
 * auto f = context.cotangent("f");                // bound to vec_id::force
 * auto g = expression::gradient(context.potential(x), x); // nothing is computed
 * auto H = expression::gradient(g, x);            // an operator (the stiffness is -H)
 *
 * expression::Program program(context);
 * program.assign(f, -g);                      // compiled once, then run: maps, gradients, pullbacks
 *
 * auto b = context.newCotangent("b"), dx = context.newTangent("dx");
 * program.run({ expression::assign(b, -g), expression::linearize(H) });
 * expression::LinearSystem system(program, H, linearSolver);
 * system.assemble();                          // whatever the solver: assembled or matrix-free
 * system.solve(b, dx);                        // Newton step
 * program.assign(x, expression::retract(x, dx));
 * @endcode
 */
#include <sofa/simulation/expression/Expression.h>
#include <sofa/simulation/expression/Context.h>
#include <sofa/simulation/expression/Differentiation.h>
#include <sofa/simulation/expression/Statement.h>
#include <sofa/simulation/expression/Program.h>
#include <sofa/simulation/expression/LinearSystem.h>
#include <sofa/simulation/expression/inspection/Formula.h>
#include <sofa/simulation/expression/inspection/PlanText.h>
