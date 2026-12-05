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

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>

#include <algorithm>
#include <map>
#include <set>

namespace sofa::simulation::expression
{

namespace
{

using Kind = Instruction::Kind;

/// Something an instruction reads or writes.
struct Resource
{
    enum class Kind
    {
        SceneVector,     ///< state, vector of the scene (type, index)
        OwnedVector,     ///< state, variable owned by the Program
        TemporaryVector, ///< state, point or not, slot in the pool of the Program
        KeptVector,      ///< state, vector of the plan
        ImportedVector,  ///< state, node kept by a linearization
        Scalar,          ///< index of the scalar
        Component,       ///< the component (its address as the most derived object)
        SceneMappings    ///< the mappings of the scene, called when a variable is propagated
    };
    Kind kind;
    const void* state { nullptr };
    const void* node { nullptr };
    int i { 0 }, j { 0 };

    auto operator<=>(const Resource&) const = default;
};

struct Access
{
    Resource resource;
    bool write;
};

class Accesses
{
public:
    Accesses(const Plan& plan, const CompileOptions& options) : m_plan(plan), m_options(options)
    {
        // the mappings called by the plan: a propagation calls them too
        for (const auto& i : plan.instructions)
            if (i.node && i.node->mapping && i.isComponentCall()) addOnce(m_mappings, componentOf(i));
    }

    /// What the instruction reads and writes.
    sofa::type::vector<Access> of(const Instruction& i) const
    {
        sofa::type::vector<Access> result;
        const auto read = [&](int v) { vector(v, false, result); };
        const auto write = [&](int v) { vector(v, true, result); };
        const auto add = [&](int v) { read(v); write(v); }; // out += ...
        const auto scalar = [&](int s, bool w) { result.push_back({ { Resource::Kind::Scalar, nullptr, nullptr, s }, w }); };
        if (i.isComponentCall() && componentOf(i)) result.push_back({ { Resource::Kind::Component, nullptr, componentOf(i) }, true });

        switch (i.kind)
        {
            case Kind::Written:
                break;
            case Kind::Clear:
                write(i.out);
                break;
            case Kind::VOp:
                read(i.a); read(i.b); write(i.out);
                break;
            case Kind::Project:
                add(i.out);
                result.push_back({ { Resource::Kind::Component, nullptr, &s_projectiveConstraints }, true });
                break;
            case Kind::Propagate:
                read(i.out);
                result.push_back({ { Resource::Kind::SceneMappings }, true });
                for (const void* m : m_mappings) result.push_back({ { Resource::Kind::Component, nullptr, m }, true });
                break;
            case Kind::Apply:
            case Kind::ApplyJ:
                read(i.a); write(i.out);
                break;
            case Kind::UpdateK:
                read(i.a);
                break;
            case Kind::ApplyJT:
            case Kind::ApplyDJT:
            case Kind::AddForce:
            case Kind::AddDForce:
            case Kind::AddMDx:
                read(i.a); read(i.b); read(i.c); add(i.out);
                break;
            case Kind::Energy:
                read(i.a); scalar(i.out, true);
                break;
            case Kind::SquaredNorm:
                read(i.a); scalar(i.out, true);
                break;
            case Kind::Dot:
                read(i.a); read(i.b); scalar(i.out, true);
                break;
            case Kind::SetScalar:
                scalar(i.out, true);
                break;
            case Kind::AddScalar:
                scalar(i.a, false); scalar(i.out, false); scalar(i.out, true);
                break;
        }
        return result;
    }

private:
    /// The component called, as the address of the most derived object: a mass is also a force
    /// field, and both base classes must give the same resource.
    static const void* componentOf(const Instruction& i)
    {
        if (!i.node) return nullptr;
        if (i.node->mapping) return dynamic_cast<const void*>(i.node->mapping);
        if (i.node->scalarFunction) return dynamic_cast<const void*>(i.node->scalarFunction);
        if (i.node->metric) return dynamic_cast<const void*>(i.node->metric);
        return nullptr;
    }

    static void addOnce(sofa::type::vector<const void*>& list, const void* item)
    {
        if (item && std::find(list.begin(), list.end(), item) == list.end()) list.push_back(item);
    }

    /// The storage of vector v, on each of its states.
    void vector(int v, bool write, sofa::type::vector<Access>& result) const
    {
        if (v < 0) return;
        for (auto* state : m_plan.vectors[v].states) storage(v, state, write, result);
    }

    void storage(int v, const core::behavior::BaseMechanicalState* state, bool write, sofa::type::vector<Access>& result) const
    {
        const auto& vector = m_plan.vectors[v];
        const auto it = std::find(vector.states.begin(), vector.states.end(), state);
        if (it == vector.states.end()) return;
        const auto k = static_cast<std::size_t>(it - vector.states.begin());

        Resource r { Resource::Kind::TemporaryVector, state };
        switch (vector.kind)
        {
            case Vector::Kind::Join:
                storage(vector.pieces[k], state, write, result);
                return;
            case Vector::Kind::Temporary:
                if (vector.slots[k] < 0) return; // never used
                r.i = vector.point;
                r.j = vector.slots[k];
                break;
            case Vector::Kind::Kept:
                r.kind = Resource::Kind::KeptVector;
                r.i = v;
                break;
            case Vector::Kind::Imported:
                r.kind = Resource::Kind::ImportedVector;
                r.node = vector.node;
                break;
            case Vector::Kind::Variable:
            {
                const auto id = m_options.sceneVectorOf ? m_options.sceneVectorOf(vector.node, state) : core::VecId::null();
                if (id.isNull())
                {
                    r.kind = Resource::Kind::OwnedVector;
                    r.node = vector.node;
                }
                else
                {
                    r.kind = Resource::Kind::SceneVector;
                    r.i = static_cast<int>(id.getType());
                    r.j = static_cast<int>(id.getIndex());
                }
                break;
            }
        }
        result.push_back({ r, write });
    }

    static inline const char s_projectiveConstraints = 0; ///< all the projective constraints, as one resource

    const Plan& m_plan;
    const CompileOptions& m_options;
    sofa::type::vector<const void*> m_mappings;
};

/// Keeps only the direct dependencies: p is removed from the dependencies of i if another
/// dependency of i already waits for p.
sofa::type::vector<sofa::type::vector<int>> withoutIndirect(const sofa::type::vector<std::set<int>>& all)
{
    const std::size_t n = all.size();
    std::vector<std::vector<bool>> waitsFor(n, std::vector<bool>(n, false)); // directly or not
    sofa::type::vector<sofa::type::vector<int>> direct(n);
    for (std::size_t i = 0; i < n; ++i)
    {
        for (const int p : all[i])
        {
            waitsFor[i][p] = true;
            for (std::size_t k = 0; k < n; ++k)
                if (waitsFor[p][k]) waitsFor[i][k] = true;
        }
        for (const int p : all[i])
        {
            const bool indirect = std::any_of(all[i].begin(), all[i].end(), [&](int q) { return q != p && waitsFor[q][p]; });
            if (!indirect) direct[i].push_back(p);
        }
    }
    return direct;
}

}  // namespace

sofa::type::vector<sofa::type::vector<int>> dependenciesOf(const Plan& plan, const CompileOptions& options)
{
    const Accesses accesses(plan, options);

    // per resource: the last instruction which wrote it, and the instructions which read it since
    struct History
    {
        int writer { -1 };
        sofa::type::vector<int> readers;
    };
    std::map<Resource, History> history;

    sofa::type::vector<std::set<int>> all(plan.instructions.size());
    for (std::size_t n = 0; n < plan.instructions.size(); ++n)
    {
        const int i = static_cast<int>(n);
        const auto list = accesses.of(plan.instructions[n]);
        for (const auto& [resource, write] : list)
        {
            const auto& h = history[resource];
            if (h.writer >= 0) all[n].insert(h.writer);                 // after the last write
            if (write) all[n].insert(h.readers.begin(), h.readers.end()); // after the reads of the old value
        }
        // reads first, then writes: a write replaces the history of the resource
        for (const auto& [resource, write] : list)
            if (!write) history[resource].readers.push_back(i);
        for (const auto& [resource, write] : list)
            if (write) history[resource] = { i, {} };
        all[n].erase(i);
    }
    return withoutIndirect(all);
}

}  // namespace sofa::simulation::expression
