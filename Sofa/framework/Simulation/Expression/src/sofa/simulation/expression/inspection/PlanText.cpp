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
#include <sofa/simulation/expression/inspection/PlanText.h>
#include <sofa/simulation/expression/inspection/Formula.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>
#include <sofa/core/behavior/BaseMechanicalState.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>

namespace sofa::simulation::expression
{

namespace
{

using Action = Task::Action;

std::string componentNameOf(const Task& task)
{
    if (!task.node)
    {
        return {};
    }
    if (task.node->mapping)
    {
        return FormulaWriter::componentName(task.node->mapping);
    }
    if (task.node->scalarFunction)
    {
        return FormulaWriter::componentName(task.node->scalarFunction);
    }
    if (task.node->metric)
    {
        return FormulaWriter::componentName(task.node->metric);
    }
    return {};
}

/// "factor*" for a factor different from 1
std::string timesFactor(SReal factor)
{
    return factor == 1 ? std::string() : FormulaWriter::number(factor) + "*";
}

/// The name of a vector of the plan; "0" for no vector (-1).
std::string vectorName(const Plan& plan, int vector)
{
    return vector >= 0 ? plan.vectors[vector].name : std::string("0");
}

/// The text of a task, e.g. "psi.addForce(f: g, x: x, v: v)".
std::string textOf(const Plan& plan, const Task& task)
{
    const std::string output = task.computesAScalar() ? plan.scalarNames[task.output] : vectorName(plan, task.output);
    const std::string component = componentNameOf(task);

    sofa::type::vector<std::string> input; // the names of the input vectors (the inputs of AddScalar are scalars)
    if (task.action != Action::AddScalar)
    {
        for (const int vector : task.inputs)
        {
            input.push_back(vectorName(plan, vector));
        }
    }

    switch (task.action)
    {
        case Action::SetToZero:
            return "resetVec(" + output + ")";

        case Action::CombineVectors:
        {
            // output = first + factor * second, each one being optional
            const int first = task.inputs[0];
            const int second = task.inputs.size() > 1 ? task.inputs[1] : -1;

            std::string sum = first >= 0 ? vectorName(plan, first) : "";
            if (second >= 0 && sum.empty())
            {
                sum = (task.factor == -1 ? "-" : timesFactor(task.factor)) + vectorName(plan, second);
            }
            else if (second >= 0)
            {
                sum += (task.factor < 0 ? " - " : " + ") + timesFactor(std::abs(task.factor)) + vectorName(plan, second);
            }
            return "vOp(" + output + " = " + (sum.empty() ? "0" : sum) + ")";
        }

        case Action::ProjectResponse:
            return "projectResponse(" + output + ")";

        case Action::PropagateToMappedStates:
            return "propagate(" + output + ")   to the mapped states";

        case Action::Apply:
            return component + ".apply(out: " + output + ", in: " + input[0] + ")";

        case Action::ApplyJ:
            return component + ".applyJ(out: " + output + ", in: " + input[0] + ")";

        case Action::ApplyJT:
            return component + ".applyJT(out: " + output + ", in: " + input[0] + ")";

        case Action::UpdateK:
            return component + ".updateK(childForce: " + input[0] + ")";

        case Action::ApplyDJT:
            return component + ".applyDJT(out: " + output + ", childForce: " + input[0] + ", dx: " + input[1]
                   + ", kFactor: " + FormulaWriter::number(task.factor) + ")";

        case Action::AddForce:
            return component + ".addForce(f: " + output + ", x: " + input[0] + ", v: " + input[1] + ")";

        case Action::AddDForce:
            return component + ".addDForce(df: " + output + ", dx: " + input[2] + ", x: " + input[0] + ", v: " + input[1]
                   + ", kFactor: " + FormulaWriter::number(task.factor)
                   + ", bFactor: " + FormulaWriter::number(task.secondFactor) + ")";

        case Action::AddMDx:
            return component + ".addMDx(f: " + output + ", dx: " + input[0] + ", factor: " + FormulaWriter::number(task.factor) + ")";

        case Action::GetPotentialEnergy:
            return output + " = " + component + ".getPotentialEnergy(x: " + input[0] + ")";

        case Action::SquaredNorm:
            return output + " = vDot(" + input[0] + ", " + input[0] + ")";

        case Action::Dot:
            return output + " = vDot(" + input[0] + ", " + input[1] + ")";

        case Action::SetScalar:
            return output + " = " + FormulaWriter::number(task.factor);

        case Action::AddScalar:
            return output + " += " + timesFactor(task.factor) + plan.scalarNames[task.inputs[0]];
    }
    return "?";
}

std::string countOf(std::size_t number, const std::string& what)
{
    return std::to_string(number) + " " + what + (number == 1 ? "" : "s");
}

std::string listOf(const sofa::type::vector<int>& numbers)
{
    std::string result;
    for (const int number : numbers)
    {
        result += (result.empty() ? "" : ", ") + std::to_string(number);
    }
    return result;
}

/// The label with its quotes escaped, for the dot language.
std::string escapedForDot(std::string label)
{
    for (std::size_t quote = label.find('"'); quote != std::string::npos; quote = label.find('"', quote + 2))
    {
        label.insert(quote, "\\");
    }
    return label;
}

/// The stage of each task: 1 + the latest stage of the tasks it waits for.
sofa::type::vector<int> stagesOf(const Plan& plan)
{
    sofa::type::vector<int> stages(plan.tasks.size(), 1);
    for (std::size_t task = 0; task < plan.tasks.size(); ++task)
    {
        for (const int dependency : plan.dependencies[task])
        {
            stages[task] = std::max(stages[task], stages[dependency] + 1);
        }
    }
    return stages;
}

}  // namespace


std::string toString(const Plan& plan)
{
    std::ostringstream text;
    for (const auto& description : plan.descriptions)
    {
        text << description;
    }

    // the tasks, and the vectors they use
    std::size_t numberOfComponentCalls = 0;
    sofa::type::vector<int> usedVectors;
    for (std::size_t task = 0; task < plan.tasks.size(); ++task)
    {
        text << std::setw(5) << task + 1 << ". " << textOf(plan, plan.tasks[task]) << "\n";

        if (plan.tasks[task].callsAComponent())
        {
            ++numberOfComponentCalls;
        }
        for (const int vector : plan.tasks[task].vectorsUsed())
        {
            if (std::find(usedVectors.begin(), usedVectors.end(), vector) == usedVectors.end())
            {
                usedVectors.push_back(vector);
            }
        }
    }

    // the definitions of the vectors which are not variables (with the pieces of the joins)
    for (std::size_t index = 0; index < usedVectors.size(); ++index)
    {
        for (const int piece : plan.vectors[usedVectors[index]].pieces)
        {
            if (std::find(usedVectors.begin(), usedVectors.end(), piece) == usedVectors.end())
            {
                usedVectors.push_back(piece);
            }
        }
    }
    std::erase_if(usedVectors, [&](int vector) { return plan.vectors[vector].storage == Vector::Storage::Variable; });

    std::size_t nameWidth = 0;
    for (const int vector : usedVectors)
    {
        nameWidth = std::max(nameWidth, plan.vectors[vector].name.size());
    }

    if (!usedVectors.empty())
    {
        text << "  where\n";
    }
    for (const int index : usedVectors)
    {
        const Vector& vector = plan.vectors[index];
        const bool isImported = vector.storage == Vector::Storage::Imported;
        text << "    " << vector.name << std::string(nameWidth - vector.name.size(), ' ') << " = " << vector.definition
             << (isImported ? "   (kept by the linearization)" : "") << "\n";
    }

    // the vectors allocated for this plan, on each state
    std::map<std::string, int> vectorsOnState;
    for (const Vector& vector : plan.vectors)
    {
        for (std::size_t stateIndex = 0; stateIndex < vector.states.size(); ++stateIndex)
        {
            int& count = vectorsOnState[vector.states[stateIndex]->getName()];
            if (vector.storage == Vector::Storage::Kept)
            {
                ++count;
            }
            if (vector.storage == Vector::Storage::Temporary)
            {
                count = std::max(count, vector.slots[stateIndex] + 1);
            }
        }
    }

    int numberOfVectors = 0;
    std::string details;
    for (const auto& [state, count] : vectorsOnState)
    {
        if (count > 0)
        {
            numberOfVectors += count;
            details += (details.empty() ? "" : ", ") + state + ": " + std::to_string(count);
        }
    }

    text << "  " << countOf(plan.tasks.size(), "task") << ", " << countOf(numberOfComponentCalls, "component call") << ", "
         << countOf(static_cast<std::size_t>(numberOfVectors), "temporary vector")
         << (details.empty() ? "" : " (" + details + ")") << "\n";
    return text.str();
}

std::string tasksToString(const Plan& plan)
{
    std::ostringstream text;
    for (const auto& description : plan.descriptions)
    {
        text << description;
    }

    // the tasks, and the tasks they wait for
    std::size_t textWidth = 0;
    for (const Task& task : plan.tasks)
    {
        textWidth = std::max(textWidth, textOf(plan, task).size());
    }

    for (std::size_t task = 0; task < plan.tasks.size(); ++task)
    {
        const std::string taskText = textOf(plan, plan.tasks[task]);
        text << std::setw(5) << task + 1 << ". " << taskText;

        sofa::type::vector<int> waitsFor;
        for (const int dependency : plan.dependencies[task])
        {
            waitsFor.push_back(dependency + 1);
        }
        std::sort(waitsFor.begin(), waitsFor.end());

        if (!waitsFor.empty())
        {
            text << std::string(textWidth - taskText.size(), ' ') << "   after " << listOf(waitsFor);
        }
        text << "\n";
    }

    // the stages: the tasks of a stage only wait for tasks of the previous stages
    const auto stages = stagesOf(plan);
    const int numberOfStages = stages.empty() ? 0 : *std::max_element(stages.begin(), stages.end());

    text << "  " << countOf(plan.tasks.size(), "task") << " in " << countOf(static_cast<std::size_t>(numberOfStages), "stage") << ":\n";
    for (int stage = 1; stage <= numberOfStages; ++stage)
    {
        sofa::type::vector<int> tasksOfTheStage;
        for (std::size_t task = 0; task < plan.tasks.size(); ++task)
        {
            if (stages[task] == stage)
            {
                tasksOfTheStage.push_back(static_cast<int>(task) + 1);
            }
        }
        text << "    stage " << stage << ": " << listOf(tasksOfTheStage) << "\n";
    }
    return text.str();
}

std::string toDot(const Plan& plan)
{
    std::ostringstream text;
    text << "digraph plan {\n  node [shape=box, fontname=\"monospace\"];\n";

    for (std::size_t task = 0; task < plan.tasks.size(); ++task)
    {
        text << "  t" << task + 1 << " [label=\"" << task + 1 << ". " << escapedForDot(textOf(plan, plan.tasks[task])) << "\""
             << (plan.tasks[task].callsAComponent() ? ", style=bold" : "") << "];\n";
    }

    for (std::size_t task = 0; task < plan.tasks.size(); ++task)
    {
        for (const int dependency : plan.dependencies[task])
        {
            text << "  t" << dependency + 1 << " -> t" << task + 1 << ";\n";
        }
    }

    text << "}\n";
    return text.str();
}

}  // namespace sofa::simulation::expression
