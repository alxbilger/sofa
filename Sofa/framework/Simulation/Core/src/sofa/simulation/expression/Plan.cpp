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
#include <sofa/simulation/expression/Plan.h>
#include <sofa/simulation/expression/Formula.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>
#include <sofa/core/behavior/BaseMechanicalState.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>

namespace sofa::simulation::expression
{

Statement assign(const Field& variable, const Field& value)
{
    if (variable.node()->op != Op::Variable)
    {
        throw std::invalid_argument("expression: only a variable can be assigned, not " + variable.node()->label());
    }
    if (variable.space() != value.space())
    {
        throw std::invalid_argument("expression: '" + variable.node()->name + "' is assigned a value of another space");
    }
    return { Statement::Kind::Assign, variable.node(), value.node() };
}

Statement evaluate(const Scalar& s)
{
    return { Statement::Kind::Evaluate, nullptr, s.node() };
}

Statement linearize(const LinOp& op)
{
    if (op.isZero()) throw std::invalid_argument("expression: linearization of the zero operator");
    return { Statement::Kind::Linearize, op.seed(), op.output() };
}

bool Instruction::isComponentCall() const
{
    switch (kind)
    {
        case Kind::Clear: case Kind::VOp: case Kind::Written:
        case Kind::SquaredNorm: case Kind::Dot: case Kind::SetScalar: case Kind::AddScalar:
            return false;
        default:
            return true;
    }
}

sofa::type::vector<int> Instruction::vectors() const
{
    switch (kind)
    {
        case Kind::SetScalar: case Kind::AddScalar:
            return {};
        case Kind::Energy: case Kind::SquaredNorm:
            return { a };
        case Kind::Dot:
            return { a, b };
        default:
        {
            sofa::type::vector<int> result;
            for (const int v : { out, a, b, c })
                if (v >= 0) result.push_back(v);
            return result;
        }
    }
}

namespace
{

/// The text of an instruction, e.g. "psi.addForce(f: g, x: x, v: v)".
std::string textOf(const Plan& plan, const Instruction& i)
{
    const auto v = [&](int k) { return plan.vectors[k].name; };
    const auto s = [&](int k) { return plan.scalarNames[k]; };
    const auto num = FormulaWriter::number;
    const auto times = [&](SReal f) { return f == 1 ? std::string() : num(f) + "*"; };
    std::string component;
    if (i.node)
    {
        if (i.node->mapping) component = FormulaWriter::componentName(i.node->mapping);
        else if (i.node->scalarFunction) component = FormulaWriter::componentName(i.node->scalarFunction);
        else if (i.node->metric) component = FormulaWriter::componentName(i.node->metric);
    }

    switch (i.kind)
    {
        case Instruction::Kind::Clear:
            return "resetVec(" + v(i.out) + ")";
        case Instruction::Kind::VOp:
        {
            std::string rhs = i.a >= 0 ? v(i.a) : "";
            if (i.b >= 0 && rhs.empty()) rhs = (i.factor == -1 ? "-" : times(i.factor)) + v(i.b);
            else if (i.b >= 0) rhs += (i.factor < 0 ? " - " : " + ") + times(std::abs(i.factor)) + v(i.b);
            return "vOp(" + v(i.out) + " = " + (rhs.empty() ? "0" : rhs) + ")";
        }
        case Instruction::Kind::Project:
            return "projectResponse(" + v(i.out) + ")";
        case Instruction::Kind::Written:
            return v(i.out) + " is written";
        case Instruction::Kind::Propagate:
            return "propagate(" + v(i.out) + ")   to the mapped states";
        case Instruction::Kind::Apply:
            return component + ".apply(out: " + v(i.out) + ", in: " + v(i.a) + ")";
        case Instruction::Kind::ApplyJ:
            return component + ".applyJ(out: " + v(i.out) + ", in: " + v(i.a) + ")";
        case Instruction::Kind::ApplyJT:
            return component + ".applyJT(out: " + v(i.out) + ", in: " + v(i.a) + ")";
        case Instruction::Kind::UpdateK:
            return component + ".updateK(childForce: " + v(i.a) + ")";
        case Instruction::Kind::ApplyDJT:
            return component + ".applyDJT(out: " + v(i.out) + ", childForce: " + v(i.a) + ", dx: " + v(i.b)
                   + ", kFactor: " + num(i.factor) + ")";
        case Instruction::Kind::AddForce:
            return component + ".addForce(f: " + v(i.out) + ", x: " + v(i.a) + ", v: " + v(i.b) + ")";
        case Instruction::Kind::AddDForce:
            return component + ".addDForce(df: " + v(i.out) + ", dx: " + v(i.c) + ", x: " + v(i.a) + ", v: " + v(i.b)
                   + ", kFactor: " + num(i.factor) + ", bFactor: " + num(i.factor2) + ")";
        case Instruction::Kind::AddMDx:
            return component + ".addMDx(f: " + v(i.out) + ", dx: " + v(i.b) + ", factor: " + num(i.factor) + ")";
        case Instruction::Kind::Energy:
            return s(i.out) + " = " + component + ".getPotentialEnergy(x: " + v(i.a) + ")";
        case Instruction::Kind::SquaredNorm:
            return s(i.out) + " = vDot(" + v(i.a) + ", " + v(i.a) + ")";
        case Instruction::Kind::Dot:
            return s(i.out) + " = vDot(" + v(i.a) + ", " + v(i.b) + ")";
        case Instruction::Kind::SetScalar:
            return s(i.out) + " = " + num(i.factor);
        case Instruction::Kind::AddScalar:
            return s(i.out) + " += " + times(i.factor) + s(i.a);
    }
    return "?";
}

}  // namespace

std::string Plan::toString() const
{
    std::ostringstream oss;
    for (const auto& d : descriptions) oss << d;

    // the instructions (the bookkeeping of the variables is not printed)
    std::size_t number = 0, calls = 0;
    sofa::type::vector<int> used;
    for (const auto& i : instructions)
    {
        if (i.kind == Instruction::Kind::Written) continue;
        oss << std::setw(5) << ++number << ". " << textOf(*this, i) << "\n";
        if (i.isComponentCall()) ++calls;
        for (const int v : i.vectors())
        {
            if (std::find(used.begin(), used.end(), v) == used.end()) used.push_back(v);
        }
    }

    // the vectors which are not variables
    for (std::size_t k = 0; k < used.size(); ++k)
    {
        const auto& vector = vectors[used[k]];
        if (vector.kind == Vector::Kind::Join)
        {
            for (const int piece : vector.pieces)
                if (std::find(used.begin(), used.end(), piece) == used.end()) used.push_back(piece);
        }
    }
    std::erase_if(used, [&](int v) { return vectors[v].kind == Vector::Kind::Variable; });
    std::size_t width = 0;
    for (const int v : used) width = std::max(width, vectors[v].name.size());
    if (!used.empty()) oss << "  where\n";
    for (const int v : used)
    {
        const auto& vector = vectors[v];
        oss << "    " << vector.name << std::string(width - vector.name.size(), ' ') << " = " << vector.definition
            << (vector.kind == Vector::Kind::Imported ? "   (kept by the linearization)" : "") << "\n";
    }

    // the vectors allocated for this plan, per state
    std::map<std::string, int> perState;
    for (const auto& vector : vectors)
    {
        for (std::size_t k = 0; k < vector.states.size(); ++k)
        {
            int& count = perState[vector.states[k]->getName()];
            if (vector.kind == Vector::Kind::Kept) ++count;
            if (vector.kind == Vector::Kind::Temporary) count = std::max(count, vector.slots[k] + 1);
        }
    }
    int nbVectors = 0;
    std::string details;
    for (const auto& [state, count] : perState)
    {
        if (count == 0) continue;
        nbVectors += count;
        details += (details.empty() ? "" : ", ") + state + ": " + std::to_string(count);
    }
    const auto count = [](std::size_t n, const std::string& what) { return std::to_string(n) + " " + what + (n == 1 ? "" : "s"); };
    oss << "  " << count(number, "instruction") << ", " << count(calls, "component call") << ", "
        << count(static_cast<std::size_t>(nbVectors), "temporary vector")
        << (details.empty() ? "" : " (" + details + ")") << "\n";
    return oss.str();
}

namespace
{

/// The number of each task, as printed (from 1; 0 for the instructions which are not tasks).
sofa::type::vector<int> taskNumbers(const Plan& plan)
{
    sofa::type::vector<int> numbers;
    int number = 0;
    for (const auto& i : plan.instructions) numbers.push_back(i.isTask() ? ++number : 0);
    return numbers;
}

/// The stage of each task: 1 + the latest stage of the tasks it waits for.
sofa::type::vector<int> stagesOf(const Plan& plan)
{
    sofa::type::vector<int> stages(plan.instructions.size(), 0);
    for (std::size_t i = 0; i < plan.instructions.size(); ++i)
    {
        if (!plan.instructions[i].isTask()) continue;
        stages[i] = 1;
        for (const int p : plan.dependencies[i]) stages[i] = std::max(stages[i], stages[p] + 1);
    }
    return stages;
}

std::string listOf(const sofa::type::vector<int>& numbers)
{
    std::string result;
    for (const int n : numbers) result += (result.empty() ? "" : ", ") + std::to_string(n);
    return result;
}

}  // namespace

std::string Plan::tasksToString() const
{
    const auto numbers = taskNumbers(*this);
    const auto stages = stagesOf(*this);

    std::ostringstream oss;
    for (const auto& d : descriptions) oss << d;

    // the tasks, and the tasks they wait for
    std::size_t width = 0;
    for (const auto& i : instructions)
        if (i.isTask()) width = std::max(width, textOf(*this, i).size());
    for (std::size_t k = 0; k < instructions.size(); ++k)
    {
        if (!numbers[k]) continue;
        const auto text = textOf(*this, instructions[k]);
        sofa::type::vector<int> after;
        for (const int p : dependencies[k]) after.push_back(numbers[p]);
        std::sort(after.begin(), after.end());
        oss << std::setw(5) << numbers[k] << ". " << text;
        if (!after.empty()) oss << std::string(width - text.size(), ' ') << "   after " << listOf(after);
        oss << "\n";
    }

    // the stages
    const int nbStages = stages.empty() ? 0 : *std::max_element(stages.begin(), stages.end());
    const int nbTasks = numbers.empty() ? 0 : *std::max_element(numbers.begin(), numbers.end());
    oss << "  " << nbTasks << (nbTasks == 1 ? " task" : " tasks") << " in " << nbStages
        << (nbStages == 1 ? " stage" : " stages") << ":\n";
    for (int stage = 1; stage <= nbStages; ++stage)
    {
        sofa::type::vector<int> tasks;
        for (std::size_t k = 0; k < instructions.size(); ++k)
            if (stages[k] == stage) tasks.push_back(numbers[k]);
        oss << "    stage " << stage << ": " << listOf(tasks) << "\n";
    }
    return oss.str();
}

std::string Plan::toDot() const
{
    const auto numbers = taskNumbers(*this);
    const auto escaped = [](std::string text)
    {
        for (std::size_t p = text.find('"'); p != std::string::npos; p = text.find('"', p + 2)) text.insert(p, "\\");
        return text;
    };

    std::ostringstream oss;
    oss << "digraph plan {\n  node [shape=box, fontname=\"monospace\"];\n";
    for (std::size_t k = 0; k < instructions.size(); ++k)
    {
        if (!numbers[k]) continue;
        oss << "  t" << numbers[k] << " [label=\"" << numbers[k] << ". " << escaped(textOf(*this, instructions[k]))
            << "\"" << (instructions[k].isComponentCall() ? ", style=bold" : "") << "];\n";
    }
    for (std::size_t k = 0; k < instructions.size(); ++k)
        for (const int p : dependencies[k]) oss << "  t" << numbers[p] << " -> t" << numbers[k] << ";\n";
    oss << "}\n";
    return oss.str();
}

}  // namespace sofa::simulation::expression
