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
#include <sofa/simulation/expression/Program.h>
#include <sofa/simulation/expression/impl/Compiler.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>
#include <sofa/core/behavior/BaseMechanicalState.h>
#include <sofa/core/behavior/BaseProjectiveConstraintSet.h>
#include <sofa/simulation/DifferentialOperations.h>
#include <sofa/simulation/MappingGraph.h>

#include <algorithm>
#include <stdexcept>

namespace sofa::simulation::expression
{

using Kind = Instruction::Kind;

Program::Program(const Context& context)
    : m_context(context)
    , m_mparams(*core::ExecParams::defaultInstance())
{
}

Program::~Program()
{
    for (const auto& [state, id] : m_allocated)
    {
        if (id.getType() == core::V_COORD) state->vFree(&m_mparams, core::VecCoordId(id));
        else state->vFree(&m_mparams, core::VecDerivId(id));
    }
}

/*****************************************************************************************
 * Statements
 *****************************************************************************************/

Program::Compiled& Program::compiled(const Statements& statements)
{
    sofa::type::vector<std::tuple<int, const Node*, const Node*>> key;
    for (const auto& s : statements) key.push_back({ static_cast<int>(s.kind), s.target.get(), s.value.get() });

    auto& c = m_plans[key];
    if (!c)
    {
        c = std::make_unique<Compiled>();
        c->plan = compile(statements, compileOptions());
    }
    return *c;
}

CompileOptions Program::compileOptions() const
{
    CompileOptions options;
    options.isSceneVariable = [this](const Node* v) { const auto b = bindingOf(*v); return b && b->scene; };
    options.sceneVectorOf = [this](const Node* v, const core::behavior::BaseMechanicalState* state)
    {
        const auto b = bindingOf(*v);
        if (!b || !b->scene) return core::VecId::null();
        return v->space == Space::Point ? core::VecId(b->point.getId(state)) : core::VecId(b->deriv.getId(state));
    };
    return options;
}

const Plan& Program::plan(const Statements& statements)
{
    return compiled(statements).plan;
}

void Program::run(const Statements& statements)
{
    run(compiled(statements));
}

void Program::assign(const Field& variable, const Field& value)
{
    run({ expression::assign(variable, value) });
}

SReal Program::evaluate(const Scalar& s)
{
    run({ expression::evaluate(s) });
    return value(s);
}

SReal Program::squaredNorm(const Field& u)
{
    return evaluate(expression::squaredNorm(u));
}

SReal Program::value(const Scalar& s) const
{
    if (s.node()->op == Op::Constant) return s.node()->factor;
    const auto it = m_values.find(s.node().get());
    if (it == m_values.end()) throw std::logic_error("expression: this scalar was not evaluated");
    return it->second;
}

/*****************************************************************************************
 * Operators
 *****************************************************************************************/

Program::Application& Program::application(const LinOp& op)
{
    auto& a = m_applications[{ op.seed().get(), op.output().get() }];
    if (!a.compiled)
    {
        // seed and output are bound to the vectors given to apply()
        a.out = m_context.graph()->freshVariable(op.output()->space, op.output()->states, "out");
        m_bindings[op.seed().get()] = {};
        m_bindings[a.out.get()] = {};

        CompileOptions options = compileOptions();
        options.appliedSeed = op.seed().get();
        a.compiled = std::make_unique<Compiled>();
        a.compiled->plan = compile({ { Statement::Kind::Assign, a.out, op.output() } }, options);
    }
    return a;
}

void Program::linearize(const LinOp& op)
{
    if (op.isZero() || isReady(application(op).compiled->plan)) return;
    run({ expression::linearize(op) });
    if (!isReady(application(op).compiled->plan))
    {
        throw std::logic_error("expression: the linearization of the operator does not prepare its application");
    }
}

void Program::apply(const LinOp& op, core::MultiVecDerivId in, core::MultiVecDerivId out)
{
    if (op.isZero())
    {
        for (auto* state : m_context.rootStates()) state->resetVec(&m_mparams, out.getId(state));
        return;
    }
    linearize(op);
    auto& a = application(op);
    m_bindings[op.seed().get()].deriv = in;
    m_bindings[a.out.get()].deriv = out;
    run(*a.compiled);
}

bool Program::isReady(const Plan& plan)
{
    for (const auto& l : plan.requirements)
    {
        const auto it = m_held.find({ l.component, l.what });
        if (it == m_held.end() || it->second.node != l.node || !isUpToDate(l.node, it->second.tick)) return false;
    }
    for (const auto& v : plan.vectors)
    {
        if (v.kind != Vector::Kind::Imported) continue;
        const auto it = m_exported.find(v.node);
        if (it == m_exported.end() || !isUpToDate(v.node, it->second.tick)) return false;
    }
    return true;
}

bool Program::isUpToDate(const Node* n, std::size_t tick)
{
    auto [it, isNew] = m_variablesOf.insert({ n, {} });
    if (isNew)
    {
        for (const Node* d : topologicalOrder({ NodePtr(NodePtr(), n) }, true)) // (non-owning pointer)
            if (d->op == Op::Variable) it->second.push_back(d);
    }
    return std::all_of(it->second.begin(), it->second.end(), [&](const Node* v) { return m_writtenAt[v] <= tick; });
}

/*****************************************************************************************
 * Vectors
 *****************************************************************************************/

std::optional<Program::Binding> Program::bindingOf(const Node& variable) const
{
    if (const auto it = m_bindings.find(&variable); it != m_bindings.end()) return it->second;
    if (const auto it = m_context.bindings().find(&variable); it != m_context.bindings().end())
    {
        return Binding { it->second.point, it->second.deriv, true };
    }
    return std::nullopt;
}

core::VecId Program::newVector(core::behavior::BaseMechanicalState* state, bool point)
{
    core::VecId result;
    if (point)
    {
        core::VecCoordId id(core::VecCoordId::V_FIRST_DYNAMIC_INDEX);
        state->vAvail(&m_mparams, id);
        state->vAlloc(&m_mparams, id);
        result = id;
    }
    else
    {
        core::VecDerivId id(core::VecDerivId::V_FIRST_DYNAMIC_INDEX);
        state->vAvail(&m_mparams, id);
        state->vAlloc(&m_mparams, id);
        result = id;
    }
    m_allocated.push_back({ state, result });
    return result;
}

std::pair<core::MultiVecCoordId, core::MultiVecDerivId> Program::ownedVector(const Node& variable)
{
    auto [it, isNew] = m_owned.insert({ &variable, {} });
    if (isNew) // allocated at the first use, zero
    {
        for (auto* state : variable.states)
        {
            const auto id = newVector(state, variable.space == Space::Point);
            state->resetVec(&m_mparams, id);
            if (variable.space == Space::Point) it->second.first.setId(state, core::VecCoordId(id));
            else it->second.second.setId(state, core::VecDerivId(id));
        }
    }
    return it->second;
}

core::MultiVecDerivId Program::vectorOf(const Field& variable)
{
    const Node& v = *variable.node();
    if (v.op != Op::Variable || v.space == Space::Point)
    {
        throw std::invalid_argument("expression: vectorOf expects a tangent or cotangent variable");
    }
    if (const auto binding = bindingOf(v)) return binding->deriv;
    return ownedVector(v).second;
}

void Program::allocate(Compiled& c)
{
    for (std::size_t v = 0; v < c.plan.vectors.size(); ++v)
    {
        const auto& vector = c.plan.vectors[v];
        for (std::size_t k = 0; k < vector.states.size(); ++k)
        {
            auto* state = vector.states[k];
            if (vector.kind == Vector::Kind::Kept)
            {
                c.kept[static_cast<int>(v)].push_back(newVector(state, vector.point));
            }
            else if (vector.kind == Vector::Kind::Temporary && vector.slots[k] >= 0)
            {
                auto& pool = m_pool[{ state, vector.point }];
                while (pool.size() <= static_cast<std::size_t>(vector.slots[k])) pool.push_back(newVector(state, vector.point));
            }
        }
    }
    c.coords.resize(c.plan.vectors.size());
    c.derivs.resize(c.plan.vectors.size());
    c.scalars.resize(c.plan.nbScalars);
    c.allocated = true;
}

void Program::resolve(Compiled& c)
{
    for (std::size_t v = 0; v < c.plan.vectors.size(); ++v)
    {
        const auto& vector = c.plan.vectors[v];
        auto& coord = c.coords[v];
        auto& deriv = c.derivs[v];
        const auto set = [&](std::size_t k, core::VecId id)
        {
            if (vector.point) coord.setId(vector.states[k], core::VecCoordId(id));
            else deriv.setId(vector.states[k], core::VecDerivId(id));
        };

        switch (vector.kind)
        {
            case Vector::Kind::Temporary:
                for (std::size_t k = 0; k < vector.states.size(); ++k)
                    if (vector.slots[k] >= 0) set(k, m_pool.at({ vector.states[k], vector.point })[vector.slots[k]]);
                break;
            case Vector::Kind::Kept:
                for (std::size_t k = 0; k < vector.states.size(); ++k) set(k, c.kept.at(static_cast<int>(v))[k]);
                break;
            case Vector::Kind::Variable:
                if (const auto binding = bindingOf(*vector.node))
                {
                    coord = binding->point;
                    deriv = binding->deriv;
                }
                else
                {
                    std::tie(coord, deriv) = ownedVector(*vector.node);
                }
                break;
            case Vector::Kind::Imported:
            {
                const auto it = m_exported.find(vector.node);
                if (it == m_exported.end()) throw std::logic_error("expression: the operator is not linearized");
                coord = it->second.coord;
                deriv = it->second.deriv;
                break;
            }
            case Vector::Kind::Join:
                for (std::size_t k = 0; k < vector.states.size(); ++k)
                {
                    const int piece = vector.pieces[k];
                    if (vector.point) set(k, c.coords[piece].getId(vector.states[k]));
                    else set(k, c.derivs[piece].getId(vector.states[k]));
                }
                break;
        }
    }
}

/*****************************************************************************************
 * Execution
 *****************************************************************************************/

void Program::run(Compiled& c)
{
    if (!c.allocated) allocate(c);
    resolve(c);
    for (const auto& i : c.plan.instructions) execute(i, c);

    for (const auto& [node, s] : c.plan.results) m_values[node] = c.scalars[s];
    for (const auto& [node, v] : c.plan.exports) m_exported[node] = { c.coords[v], c.derivs[v], m_tick };
}

void Program::written(const Node& variable)
{
    m_writtenAt[&variable] = ++m_tick;

    const auto binding = bindingOf(variable);
    if (!binding || !binding->scene) return;
    core::MechanicalParams mp(m_mparams);
    if (variable.space == Space::Point)
        common::DifferentialOperations::pushforwardCoord(m_context.mappingGraph(), mp, binding->point);
    else if (variable.space == Space::Tangent)
        common::DifferentialOperations::pushforwardTangent(m_context.mappingGraph(), mp, binding->deriv);
}

/// The only place calling the components.
void Program::execute(const Instruction& i, Compiled& c)
{
    const auto& vectors = c.plan.vectors;
    const auto X = [&](int v) { return c.coords[v]; };
    const auto D = [&](int v) { return c.derivs[v]; };
    const auto covers = [&](int v, core::behavior::BaseMechanicalState* s)
    {
        return v >= 0 && std::binary_search(vectors[v].states.begin(), vectors[v].states.end(), s);
    };
    const auto id = [&](int v, core::behavior::BaseMechanicalState* s) -> core::VecId
    {
        if (!covers(v, s)) return core::VecId::null();
        if (vectors[v].point) return c.coords[v].getId(s);
        return c.derivs[v].getId(s);
    };
    core::MechanicalParams mp(m_mparams);

    switch (i.kind)
    {
        case Kind::Clear:
            for (auto* s : vectors[i.out].states) s->resetVec(&mp, id(i.out, s));
            break;
        case Kind::VOp:
            for (auto* s : vectors[i.out].states)
            {
                if (i.a == i.out && !covers(i.b, s)) continue; // out = out
                s->vOp(&mp, id(i.out, s), id(i.a, s), id(i.b, s), i.factor);
            }
            break;
        case Kind::Project:
            // the constraints on the states of the vector
            mp.setDx(D(i.out));
            m_context.mappingGraph().algorithms.traverse_([&](core::behavior::BaseProjectiveConstraintSet& constraint)
            {
                const auto& states = constraint.getMechanicalStates();
                if (std::all_of(states.begin(), states.end(), [&](auto* s) { return covers(i.out, s); }))
                {
                    constraint.projectResponse(&mp, D(i.out));
                }
            });
            break;
        case Kind::Written:
        case Kind::Propagate:
            written(*i.node);
            break;

        case Kind::Apply:
            i.node->mapping->apply(&mp, X(i.out), X(i.a));
            break;
        case Kind::ApplyJ:
            i.node->mapping->applyJ(&mp, D(i.out), D(i.a));
            break;
        case Kind::ApplyJT:
            i.node->mapping->applyJT(&mp, D(i.out), D(i.a));
            break;
        case Kind::UpdateK:
            i.node->mapping->updateK(&mp, D(i.a));
            break;
        case Kind::ApplyDJT:
            mp.setDx(D(i.b));
            mp.setF(D(i.a)); // some mappings read the cotangent in mparams instead of the argument
            mp.setKFactor(i.factor);
            i.node->mapping->applyDJT(&mp, D(i.out), D(i.a));
            break;

        case Kind::AddForce:
            i.node->scalarFunction->addForce(&mp, D(i.out), X(i.a), D(i.b));
            break;
        case Kind::AddDForce:
            mp.setKFactor(i.factor);
            mp.setBFactor(i.factor2);
            i.node->scalarFunction->addDForce(&mp, D(i.out), D(i.c), X(i.a), D(i.b));
            break;
        case Kind::AddMDx:
            mp.setDx(D(i.b));
            i.node->metric->addMDx(&mp, D(i.out), i.factor);
            break;

        case Kind::Energy:
            c.scalars[i.out] = i.node->scalarFunction->getPotentialEnergy(&mp, X(i.a));
            break;
        case Kind::SquaredNorm:
            c.scalars[i.out] = 0;
            for (auto* s : vectors[i.a].states) c.scalars[i.out] += s->vDot(&mp, id(i.a, s), id(i.a, s));
            break;
        case Kind::Dot:
            // on the states of both fields (zero elsewhere)
            c.scalars[i.out] = 0;
            for (auto* s : vectors[i.a].states)
            {
                const auto& other = vectors[i.b].states;
                if (std::find(other.begin(), other.end(), s) != other.end())
                {
                    c.scalars[i.out] += s->vDot(&mp, id(i.a, s), id(i.b, s));
                }
            }
            break;
        case Kind::SetScalar:
            c.scalars[i.out] = i.factor;
            break;
        case Kind::AddScalar:
            c.scalars[i.out] += i.factor * c.scalars[i.a];
            break;
    }

    if (i.isComponentCall()) ++m_nbComponentCalls;
    if (i.prepares.component) m_held[{ i.prepares.component, i.prepares.what }] = { i.prepares.node, m_tick };
}

}  // namespace sofa::simulation::expression
