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
#include <sofa/simulation/expression/impl/Dependencies.h>
#include <sofa/simulation/expression/inspection/Formula.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>
#include <sofa/core/behavior/BaseMechanicalState.h>

#include <algorithm>
#include <map>
#include <set>
#include <cstdint>
#include <sstream>

namespace sofa::simulation::expression
{

namespace
{

using Action = Task::Action;

/// A resource read or written by a task, e.g. "vector position of state X" or "component psi".
struct Access
{
    std::string resource;
    bool isWrite;
};

/**
 * A readable and unique text for an object of the scene: its name, and its address. The address
 * is the one of the most derived object: a mass, which is also a force field, gives the same text
 * through both of its base classes.
 */
std::string textOf(const core::objectmodel::Base* object)
{
    std::ostringstream text;
    text << FormulaWriter::componentName(object) << " (" << dynamic_cast<const void*>(object) << ")";
    return text.str();
}

/// The component called by the task, or nullptr.
const core::objectmodel::Base* componentCalledBy(const Task& task)
{
    if (!task.node || !task.callsAComponent())
    {
        return nullptr;
    }

    if (task.node->mapping)
    {
        return task.node->mapping;
    }
    if (task.node->metric)
    {
        return task.node->metric;
    }
    return task.node->scalarFunction;
}

std::string componentResource(const core::objectmodel::Base* component)
{
    return "component " + textOf(component);
}

/// What the tasks of a plan read and write.
class Accesses
{
public:
    Accesses(const Plan& plan, const CompileOptions& options)
        : m_plan(plan)
        , m_options(options)
    {
        // Pushing a variable to the mapped states calls the mappings: the mappings the plan calls
        for (const Task& task : plan.tasks)
        {
            const auto* component = componentCalledBy(task);
            if (component && task.node->mapping)
            {
                const std::string resource = componentResource(component);
                if (std::find(m_mappings.begin(), m_mappings.end(), resource) == m_mappings.end())
                {
                    m_mappings.push_back(resource);
                }
            }
        }
    }

    sofa::type::vector<Access> of(const Task& task) const
    {
        sofa::type::vector<Access> accesses;

        // the calls of a component keep their order: it keeps data from one call to the next
        if (const auto* component = componentCalledBy(task))
        {
            accesses.push_back({ componentResource(component), true });
        }

        switch (task.action)
        {
            case Action::SetToZero:
            {
                addVector(task.output, true, accesses);
                break;
            }

            case Action::CombineVectors:
            case Action::Apply:
            case Action::ApplyJ:
            {
                addInputs(task, accesses);
                addVector(task.output, true, accesses);
                break;
            }

            case Action::UpdateK:
            {
                addInputs(task, accesses);
                break;
            }

            case Action::ProjectResponse:
            {
                addVector(task.output, false, accesses);
                addVector(task.output, true, accesses);
                accesses.push_back({ "the projective constraints", true });
                break;
            }

            case Action::PropagateToMappedStates:
            {
                addVector(task.output, false, accesses);
                accesses.push_back({ "the mapped states", true });
                for (const auto& mapping : m_mappings)
                {
                    accesses.push_back({ mapping, true });
                }
                break;
            }

            case Action::ApplyJT:
            case Action::ApplyDJT:
            case Action::AddForce:
            case Action::AddDForce:
            case Action::AddMDx:
            {
                // they add to their output: they read it and write it
                addInputs(task, accesses);
                addVector(task.output, false, accesses);
                addVector(task.output, true, accesses);
                break;
            }

            case Action::GetPotentialEnergy:
            case Action::SquaredNorm:
            case Action::Dot:
            {
                addInputs(task, accesses);
                accesses.push_back({ "scalar " + std::to_string(task.output), true });
                break;
            }

            case Action::SetScalar:
            {
                accesses.push_back({ "scalar " + std::to_string(task.output), true });
                break;
            }

            case Action::AddScalar:
            {
                accesses.push_back({ "scalar " + std::to_string(task.inputs[0]), false });
                accesses.push_back({ "scalar " + std::to_string(task.output), false });
                accesses.push_back({ "scalar " + std::to_string(task.output), true });
                break;
            }
        }

        return accesses;
    }

private:
    void addInputs(const Task& task, sofa::type::vector<Access>& accesses) const
    {
        for (const int input : task.inputs)
        {
            addVector(input, false, accesses);
        }
    }

    /// The storage of the vector, on each of its states.
    void addVector(int vector, bool isWrite, sofa::type::vector<Access>& accesses) const
    {
        if (vector < 0)
        {
            return;
        }

        const Vector& planVector = m_plan.vectors[vector];
        for (std::size_t stateIndex = 0; stateIndex < planVector.states.size(); ++stateIndex)
        {
            const std::string storage = storageOf(vector, stateIndex);
            if (!storage.empty())
            {
                accesses.push_back({ storage + " of state " + textOf(planVector.states[stateIndex]), isWrite });
            }
        }
    }

    /// The storage of the vector on one of its states: the same text for two vectors sharing it.
    std::string storageOf(int vector, std::size_t stateIndex) const
    {
        const Vector& planVector = m_plan.vectors[vector];
        const std::string kind = planVector.isPoint ? "positions" : "derivatives";

        switch (planVector.storage)
        {
            case Vector::Storage::Join:
            {
                const int piece = planVector.pieces[stateIndex];
                const auto& pieceStates = m_plan.vectors[piece].states;
                const auto* state = planVector.states[stateIndex];
                const auto position = std::find(pieceStates.begin(), pieceStates.end(), state) - pieceStates.begin();
                return storageOf(piece, static_cast<std::size_t>(position));
            }

            case Vector::Storage::Temporary:
                return "temporary vector of " + kind + " " + std::to_string(planVector.slots[stateIndex]);

            case Vector::Storage::Kept:
                return "kept vector " + std::to_string(vector);

            case Vector::Storage::Imported:
                return "imported vector " + planVector.name + " (" + std::to_string(reinterpret_cast<std::uintptr_t>(planVector.node)) + ")";

            case Vector::Storage::Variable:
            {
                const auto* state = planVector.states[stateIndex];
                const auto sceneVector = m_options.sceneVectorOf ? m_options.sceneVectorOf(planVector.node, state)
                                                                 : core::VecId::null();
                if (sceneVector.isNull())
                {
                    return "variable " + planVector.name + " (" + std::to_string(reinterpret_cast<std::uintptr_t>(planVector.node)) + ")";
                }
                return "scene vector " + sceneVector.getName();
            }
        }
        return {};
    }

    const Plan& m_plan;
    const CompileOptions& m_options;
    sofa::type::vector<std::string> m_mappings;
};

/**
 * Keeps only the direct dependencies: A is removed from the dependencies of a task if another of
 * its dependencies already waits for A.
 */
sofa::type::vector<sofa::type::vector<int>> withoutIndirectDependencies(const sofa::type::vector<std::set<int>>& dependencies)
{
    const std::size_t numberOfTasks = dependencies.size();

    // waitsFor[task][other]: the task waits for the other one, directly or not
    std::vector<std::vector<bool>> waitsFor(numberOfTasks, std::vector<bool>(numberOfTasks, false));
    sofa::type::vector<sofa::type::vector<int>> direct(numberOfTasks);

    for (std::size_t task = 0; task < numberOfTasks; ++task)
    {
        for (const int dependency : dependencies[task])
        {
            waitsFor[task][dependency] = true;
            for (std::size_t other = 0; other < numberOfTasks; ++other)
            {
                if (waitsFor[dependency][other])
                {
                    waitsFor[task][other] = true;
                }
            }
        }

        for (const int dependency : dependencies[task])
        {
            bool isIndirect = false;
            for (const int otherDependency : dependencies[task])
            {
                isIndirect = isIndirect || (otherDependency != dependency && waitsFor[otherDependency][dependency]);
            }

            if (!isIndirect)
            {
                direct[task].push_back(dependency);
            }
        }
    }

    return direct;
}

}  // namespace


sofa::type::vector<sofa::type::vector<int>> dependenciesOf(const Plan& plan, const CompileOptions& options)
{
    const Accesses accesses(plan, options);

    // For each resource: the last task which wrote it, and the tasks which read it since
    struct History
    {
        int lastWriter { -1 };
        sofa::type::vector<int> readersSinceTheLastWrite;
    };
    std::map<std::string, History> historyOf;

    sofa::type::vector<std::set<int>> dependencies(plan.tasks.size());

    for (std::size_t index = 0; index < plan.tasks.size(); ++index)
    {
        const int task = static_cast<int>(index);
        const auto accessesOfTheTask = accesses.of(plan.tasks[index]);

        // the task waits for the last write of what it uses, and, if it writes, for the reads of the old value
        for (const auto& [resource, isWrite] : accessesOfTheTask)
        {
            const History& history = historyOf[resource];
            if (history.lastWriter >= 0)
            {
                dependencies[index].insert(history.lastWriter);
            }
            if (isWrite)
            {
                dependencies[index].insert(history.readersSinceTheLastWrite.begin(), history.readersSinceTheLastWrite.end());
            }
        }

        // the reads first, then the writes: a write starts a new history of the resource
        for (const auto& [resource, isWrite] : accessesOfTheTask)
        {
            if (!isWrite)
            {
                historyOf[resource].readersSinceTheLastWrite.push_back(task);
            }
        }
        for (const auto& [resource, isWrite] : accessesOfTheTask)
        {
            if (isWrite)
            {
                historyOf[resource] = { task, {} };
            }
        }

        dependencies[index].erase(task);
    }

    return withoutIndirectDependencies(dependencies);
}

}  // namespace sofa::simulation::expression
