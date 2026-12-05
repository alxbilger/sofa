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

#include <string>

/**
 * @file PlanText.h
 * @brief Printing of a plan (see Program::plan): its instructions, and its tasks.
 */
namespace sofa::simulation::expression
{

/// The instructions, numbered as in the plan, then the vectors they use.
SOFA_SIMULATION_EXPRESSION_API std::string toString(const Plan& plan);

/// The instructions as tasks: each one with the tasks it waits for, then the stages (the tasks
/// of a stage only wait for tasks of the previous stages).
SOFA_SIMULATION_EXPRESSION_API std::string tasksToString(const Plan& plan);

/// The graph of the tasks, in the Graphviz format (e.g. dot -Tsvg plan.dot -o plan.svg).
SOFA_SIMULATION_EXPRESSION_API std::string toDot(const Plan& plan);

}  // namespace sofa::simulation::expression
