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
#include <sofa/simulation/expression/Formula.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>
#include <sofa/core/behavior/BaseMechanicalState.h>
#include <sofa/core/behavior/BaseProjectiveConstraintSet.h>
#include <sofa/simulation/DifferentialOperations.h>
#include <sofa/simulation/MappingGraph.h>
#include <sofa/simulation/MappingGraphMechanicalOperations.h>

#include <sstream>
#include <stdexcept>
#include <algorithm>
#include <functional>
#include <unordered_set>
#include <unordered_map>
#include <iomanip>

namespace sofa::simulation::expression
{

using common::DifferentialOperations;
using common::MappingGraphMechanicalOperations;

namespace
{

/// The component method(s) a node is lowered to.
const char* loweringOf(const Node& n)
{
    switch (n.op)
    {
        case Op::Variable: return "bound or owned vector";
        case Op::Zero: return "resetVec";
        case Op::Constant: return "-";
        case Op::Join: return "alias (no copy)";
        case Op::Sum: return "resetVec ; vOp(out += term)*";
        case Op::Scale: return "vOp(out = factor * in)";
        case Op::Retract: return "vOp(out = x + t)";
        case Op::Project: return "vOp(out = in) ; projectResponse";
        case Op::Map: return "BaseMapping::apply";
        case Op::Pushforward: return "BaseMapping::applyJ";
        case Op::Pullback: return "resetVec ; BaseMapping::applyJT";
        case Op::PreparePullbackDerivative: return "BaseMapping::updateK";
        case Op::PullbackDerivative: return "resetVec ; BaseMapping::applyDJT (kFactor=1, dx=t, f=c)";
        case Op::Value: return "BaseForceField::getPotentialEnergy";
        case Op::Gradient: return "resetVec ; BaseForceField::addForce ; vOp(out = -out)";
        case Op::GradientDerivative: return "resetVec ; BaseForceField::addDForce (kFactor=-a, bFactor=-b)";
        case Op::MetricProduct: return "resetVec ; BaseMass::addMDx (dx=t, factor=1)";
    }
    return "?";
}

bool isLinearizationOp(Op op)
{
    return op == Op::Map || op == Op::Gradient || op == Op::PreparePullbackDerivative;
}

/// Ops whose component method adds to its output vector (instead of overwriting it).
bool accumulates(Op op)
{
    return op == Op::Pullback || op == Op::PullbackDerivative || op == Op::Gradient
        || op == Op::GradientDerivative || op == Op::MetricProduct;
}

/// Can @p n be computed directly in the vector of the Sum using it? It must accumulate, and this
/// Sum must be its only consumer among the nodes in use.
bool fusableIntoSum(const Node& n, const std::unordered_map<const Node*, Graph::Usage>& usage)
{
    if (!accumulates(n.op)) return false;
    const auto it = usage.find(&n);
    return it != usage.end() && it->second.nbConsumers == 1 && it->second.consumer->op == Op::Sum
        && it->second.consumer->isField();
}

std::pair<const void*, Op> componentKey(const Node& n)
{
    const void* component = n.mapping ? static_cast<const void*>(n.mapping)
                          : n.scalarFunction ? static_cast<const void*>(n.scalarFunction)
                                             : static_cast<const void*>(n.metric);
    return { component, n.op };
}

}  // namespace

Program::Program(const Context& context)
    : m_context(context)
    , m_mparams(*core::ExecParams::defaultInstance())
    , m_vop(&m_mparams, context.mappingGraph().getRootNode())
{
}

Program::~Program()
{
    for (auto& [node, s] : m_slots)
    {
        if (!s.allocated) continue;
        for (auto* state : node->states)
        {
            if (node->space == Space::Point)
                state->vFree(&m_mparams, s.pointW.getId(state));
            else
                state->vFree(&m_mparams, s.derivW.getId(state));
        }
    }
}

void Program::updateUsage()
{
    m_usage = m_context.graph()->usage();
}

bool Program::isFused(const Node& n)
{
    return fusableIntoSum(n, m_usage) && !slot(&n).evaluated && !m_storedIn.contains(&n);
}

void Program::executeFused(const Node& n, core::MultiVecDerivId out)
{
    if (n.linearization) ensureLinearized(n.linearization.get());
    ++m_nbExecutedTasks;
    accumulate(n, out);
    if (isLinearizationOp(n.op))
    {
        slot(&n).linearized = true; // its value is not available, but the component is linearized
        m_componentLinearization[componentKey(n)] = &n;
    }
}

void Program::accumulate(const Node& n, core::MultiVecDerivId out)
{
    core::MechanicalParams mp(m_mparams);
    const auto in = [&](std::size_t i) -> const Slot& { return slot(n.inputs[i].get()); };
    switch (n.op)
    {
        case Op::Pullback:
            n.mapping->applyJT(&mp, out, in(1).deriv);
            break;
        case Op::PullbackDerivative:
            mp.setDx(in(2).deriv);
            mp.setF(in(1).deriv); // some mappings read the cotangent from mparams instead of the argument
            mp.setKFactor(1);
            n.mapping->applyDJT(&mp, out, in(1).deriv);
            break;
        case Op::Gradient: // SOFA computes the force, -g
            n.scalarFunction->addForce(&mp, out, in(0).point, in(1).deriv);
            break;
        case Op::GradientDerivative:
            // a dg/dy t + b dg/dr t = -(a K t + b B t), with K = df/dy and B = df/dr
            mp.setKFactor(-n.factor);
            mp.setBFactor(-n.factor2);
            n.scalarFunction->addDForce(&mp, out, in(2).deriv, in(0).point, in(1).deriv);
            break;
        case Op::MetricProduct:
            // TODO: BaseMass has no point argument: the metric is evaluated at the current state
            mp.setDx(in(1).deriv);
            n.metric->addMDx(&mp, out, 1.0);
            break;
        default:
            throw std::logic_error("expression: " + n.label() + " does not accumulate into its output");
    }
}

const Context::Binding* Program::bindingOf(const Node& variable) const
{
    if (const auto it = m_overrides.find(&variable); it != m_overrides.end())
    {
        return &it->second;
    }
    const auto& bindings = m_context.bindings();
    const auto it = bindings.find(&variable);
    return it != bindings.end() ? &it->second : nullptr;
}

void Program::assign(const Field& variable, const Field& value)
{
    const Node& var = *variable.node();
    if (var.op != Op::Variable)
    {
        throw std::logic_error("expression: only variables can be assigned, not " + var.label());
    }
    if (var.space != value.space())
    {
        throw std::logic_error("expression: cannot assign a value of another space to '" + var.name + "'");
    }

    run(variable.node());
    run(value.node());
    store(var, slot(value.node().get()));
    written(var);

    // From now on, the value is read from the variable, unless:
    // - the value is itself a variable: it keeps its own storage (saved <- x is a copy, x is
    //   still x and may change independently)
    // - the value depends on the variable, as in v <- v + dv: it changed with the assignment
    const auto deps = topologicalOrder({value.node()}, true);
    if (value.node()->op != Op::Variable && std::find(deps.begin(), deps.end(), &var) == deps.end())
    {
        m_storedIn[value.node().get()] = &var;
        Slot& v = slot(value.node().get()); // read from the variable from now on
        v.point = slot(&var).point;
        v.deriv = slot(&var).deriv;
        v.bound = slot(&var).bound;
    }
}

void Program::store(const Node& var, const Slot& source)
{
    Slot& target = slot(&var);
    core::MechanicalParams mp(m_mparams);
    for (auto* state : var.states)
    {
        if (var.space == Space::Point)
        {
            if (target.pointW.getId(state) != source.point.getId(state))
                state->vOp(&mp, target.pointW.getId(state), source.point.getId(state));
        }
        else
        {
            if (target.derivW.getId(state) != source.deriv.getId(state))
                state->vOp(&mp, target.derivW.getId(state), source.deriv.getId(state));
        }
    }

    // keep the mapped states of the scene consistent with the root states
    if (target.bound)
    {
        const auto& graph = m_context.mappingGraph();
        if (var.space == Space::Point)
            DifferentialOperations::pushforwardCoord(graph, mp, target.pointW);
        else if (var.space == Space::Tangent)
            DifferentialOperations::pushforwardTangent(graph, mp, target.derivW);
        // TODO: cotangents of the mapped states (pushforward of the cotangents does not exist)
    }
}

void Program::written(const Node& var)
{
    // does n depend on the variable? (optionally through the values stored in variables)
    std::unordered_map<const Node*, bool> memo;
    std::function<bool(const Node*, bool)> dependsOnVar = [&](const Node* n, bool throughStorage) -> bool
    {
        if (n == &var) return true;
        if (const auto it = memo.find(n); it != memo.end()) return it->second;
        bool d = false;
        for (const auto& i : n->inputs) d = d || dependsOnVar(i.get(), throughStorage);
        if (!d && n->linearization) d = dependsOnVar(n->linearization.get(), throughStorage);
        if (!d && throughStorage)
        {
            if (const auto s = m_storedIn.find(n); s != m_storedIn.end()) d = dependsOnVar(s->second, true);
        }
        return memo[n] = d;
    };

    // forget the values stored in this variable, and those computed from it
    for (auto it = m_storedIn.begin(); it != m_storedIn.end();)
    {
        const bool stale = it->second == &var || dependsOnVar(it->first, false);
        it = stale ? m_storedIn.erase(it) : std::next(it);
    }

    // invalidate the nodes depending on the variable
    memo.clear();
    for (auto& [node, s] : m_slots)
    {
        if (dependsOnVar(node, true))
        {
            s.evaluated = false;
            s.linearized = false;
        }
    }
    for (auto it = m_componentLinearization.begin(); it != m_componentLinearization.end();)
    {
        it = slot(it->second).linearized ? std::next(it) : m_componentLinearization.erase(it);
    }
}

SReal Program::evaluate(const Scalar& s)
{
    run(s.node());
    return slot(s.node().get()).scalar;
}

SReal Program::squaredNorm(const Field& f)
{
    if (f.space() == Space::Point || f.space() == Space::Scalar)
    {
        throw std::logic_error("expression: squaredNorm of a point or a scalar");
    }
    run(f.node());
    const auto id = slot(f.node().get()).deriv;
    SReal result = 0;
    for (auto* state : f.node()->states)
    {
        result += state->vDot(&m_mparams, id.getId(state), id.getId(state));
    }
    return result;
}

core::MultiVecDerivId Program::materialize(const Field& f)
{
    run(f.node());
    Slot& s = slot(f.node().get());
    if (s.derivW.isNull() && !s.allocated)
    {
        const auto readId = s.deriv;
        allocate(*f.node(), s);
        core::MechanicalParams mp(m_mparams);
        for (auto* state : f.node()->states)
        {
            state->vOp(&mp, s.derivW.getId(state), readId.getId(state));
        }
    }
    return s.derivW;
}

void Program::apply(const LinOp& op, core::MultiVecDerivId in, core::MultiVecDerivId out)
{
    if (op.isZero())
    {
        m_vop.v_clear(out);
        return;
    }

    m_overrides[op.seed().get()].deriv = in;

    // Only the nodes depending on the seed are re-evaluated. The linearization nodes do not
    // depend on it: they are reused from one application to the next.
    // TODO: cache this set per operator
    std::unordered_set<const Node*> dependsOnSeed { op.seed().get() };
    for (const Node* n : topologicalOrder({op.output()}, true))
    {
        bool depends = n == op.seed().get();
        for (const auto& i : n->inputs)
        {
            depends |= dependsOnSeed.contains(i.get());
        }
        if (depends)
        {
            dependsOnSeed.insert(n);
            slot(n).evaluated = false;
        }
    }

    run(op.output());
    const Slot& s = slot(op.output().get());
    core::MechanicalParams mp(m_mparams);
    for (auto* state : op.output()->states)
    {
        state->vOp(&mp, out.getId(state), s.deriv.getId(state));
    }
}

void Program::linearize(const LinOp& op)
{
    if (op.isZero()) return;
    updateUsage();
    std::unordered_set<const Node*> dependsOnSeed { op.seed().get() };
    for (const Node* n : topologicalOrder({op.output()}, true))
    {
        bool depends = n == op.seed().get();
        for (const auto& i : n->inputs)
        {
            depends |= dependsOnSeed.contains(i.get());
        }
        if (depends)
        {
            dependsOnSeed.insert(n);
            continue;
        }
        if (!slot(n).evaluated && !isFused(*n)) // a fused node is computed by its sum
        {
            if (n->linearization) ensureLinearized(n->linearization.get());
            execute(*n);
        }
        if (isLinearizationOp(n->op))
        {
            ensureLinearized(n);
        }
    }
}

void Program::run(const NodePtr& root)
{
    // TODO: execute independent tasks in parallel with a TaskScheduler (the DAG gives the
    // dependencies: inputs + linearization)
    updateUsage();
    for (const Node* n : topologicalOrder({root}, true))
    {
        if (slot(n).evaluated) continue;
        if (n != root.get() && isFused(*n)) continue; // computed by its sum, in the vector of the sum
        if (n->linearization)
        {
            ensureLinearized(n->linearization.get());
        }
        execute(*n);
    }
}

void Program::ensureLinearized(const Node* lin)
{
    const auto key = componentKey(*lin);
    const auto it = m_componentLinearization.find(key);
    if (slot(lin).linearized && it != m_componentLinearization.end() && it->second == lin)
    {
        return; // the component holds the right linearization
    }
    if (lin->linearization)
    {
        ensureLinearized(lin->linearization.get());
    }
    execute(*lin, true);
}

void Program::allocate(const Node& node, Slot& s)
{
    if (!s.allocated)
    {
        // only on the states the value lives on: each state gives its own free index
        for (auto* state : node.states)
        {
            if (node.space == Space::Point)
            {
                core::VecCoordId id(core::VecCoordId::V_FIRST_DYNAMIC_INDEX);
                state->vAvail(&m_mparams, id);
                state->vAlloc(&m_mparams, id);
                s.pointW.setId(state, id);
            }
            else
            {
                core::VecDerivId id(core::VecDerivId::V_FIRST_DYNAMIC_INDEX);
                state->vAvail(&m_mparams, id);
                state->vAlloc(&m_mparams, id);
                s.derivW.setId(state, id);
            }
        }
        s.allocated = true;
    }
    // the node computes its value in its own vector (even if it was read from a variable before)
    s.point = core::ConstMultiVecCoordId(s.pointW);
    s.deriv = core::ConstMultiVecDerivId(s.derivW);
    s.bound = false;
}

void Program::execute(const Node& n, bool forLinearization)
{
    Slot& out = slot(&n);

    // value already stored in a variable by an assignment (reading it does not linearize the
    // component: the node is then executed)
    if (const auto it = m_storedIn.find(&n); !forLinearization && it != m_storedIn.end())
    {
        const Node& var = *it->second;
        if (!slot(&var).evaluated) execute(var);
        const Slot& v = slot(&var);
        out.point = v.point;
        out.deriv = v.deriv;
        out.bound = v.bound;
        out.evaluated = true;
        return;
    }

    ++m_nbExecutedTasks;
    auto in = [&](std::size_t i) -> Slot& { return slot(n.inputs[i].get()); };
    core::MechanicalParams mp(m_mparams);

    auto clear = [&]()
    {
        for (auto* state : n.states)
        {
            state->resetVec(&mp, out.derivW.getId(state));
        }
    };

    switch (n.op)
    {
        case Op::Variable:
            if (const auto* binding = bindingOf(n))
            {
                out.pointW = binding->point;
                out.derivW = binding->deriv;
                out.point = binding->point;
                out.deriv = binding->deriv;
                out.bound = true;
            }
            else if (!out.allocated)
            {
                allocate(n, out); // owned variable, zero until assigned
                if (n.space == Space::Point)
                {
                    for (auto* state : n.states) state->resetVec(&mp, out.pointW.getId(state));
                }
                else
                {
                    clear();
                }
            }
            break;
        case Op::Constant:
            out.scalar = n.factor;
            break;

        case Op::Zero:
            allocate(n, out);
            clear();
            break;

        case Op::Join:
            out.point = core::ConstMultiVecCoordId();
            out.deriv = core::ConstMultiVecDerivId();
            for (const auto& piece : n.inputs)
            {
                const Slot& p = slot(piece.get());
                for (auto* state : piece->states)
                {
                    if (n.space == Space::Point)
                        out.point.setId(state, p.point.getId(state));
                    else
                        out.deriv.setId(state, p.deriv.getId(state));
                }
            }
            break;

        case Op::Sum:
            if (n.space == Space::Scalar)
            {
                out.scalar = 0;
                for (const auto& term : n.inputs) out.scalar += slot(term.get()).scalar;
                break;
            }
            if (n.space == Space::Point)
            {
                throw std::logic_error("expression: points cannot be summed");
            }
            allocate(n, out);
            clear();
            {
                // The fused terms add their value directly into the vector of the sum
                type::vector<bool> fused(n.inputs.size());
                for (std::size_t i = 0; i < n.inputs.size(); ++i) fused[i] = isFused(*n.inputs[i]);

                // addForce adds forces, i.e. -gradients: add all of them first, then negate once
                bool hasForces = false;
                for (std::size_t i = 0; i < n.inputs.size(); ++i)
                {
                    if (fused[i] && n.inputs[i]->op == Op::Gradient)
                    {
                        executeFused(*n.inputs[i], out.derivW);
                        hasForces = true;
                    }
                }
                if (hasForces)
                {
                    for (auto* state : n.states)
                    {
                        const auto id = out.derivW.getId(state);
                        state->vOp(&mp, id, core::ConstVecId::null(), id, -1.0);
                    }
                }
                for (std::size_t i = 0; i < n.inputs.size(); ++i)
                {
                    if (fused[i] && n.inputs[i]->op != Op::Gradient) executeFused(*n.inputs[i], out.derivW);
                }

                // the other terms were computed in their own vectors
                for (std::size_t i = 0; i < n.inputs.size(); ++i)
                {
                    if (fused[i]) continue;
                    const Slot& t = slot(n.inputs[i].get());
                    for (auto* state : n.inputs[i]->states)
                    {
                        const auto id = out.derivW.getId(state);
                        state->vOp(&mp, id, id, t.deriv.getId(state), 1.0);
                    }
                }
            }
            break;

        case Op::Scale:
            if (n.space == Space::Scalar)
            {
                out.scalar = n.factor * in(0).scalar;
                break;
            }
            allocate(n, out);
            for (auto* state : n.states)
            {
                state->vOp(&mp, out.derivW.getId(state), core::ConstVecId::null(), in(0).deriv.getId(state), n.factor);
            }
            break;

        case Op::Retract:
            allocate(n, out);
            for (auto* state : n.states)
            {
                state->vOp(&mp, out.pointW.getId(state), in(0).point.getId(state), in(1).deriv.getId(state), 1.0);
            }
            break;

        case Op::Project:
        {
            allocate(n, out);
            for (auto* state : n.states)
            {
                state->vOp(&mp, out.derivW.getId(state), in(0).deriv.getId(state));
            }
            // the constraints on the states of the field (the vector exists only on these states)
            mp.setDx(out.derivW);
            m_context.mappingGraph().algorithms.traverse_([&](core::behavior::BaseProjectiveConstraintSet& constraint)
            {
                const auto& states = constraint.getMechanicalStates();
                if (std::all_of(states.begin(), states.end(),
                                [&](auto* state) { return !out.derivW.getId(state).isNull(); }))
                {
                    constraint.projectResponse(&mp, out.derivW);
                }
            });
            break;
        }

        // ---- mapping ops: sign-free ----

        case Op::Map:
            allocate(n, out);
            n.mapping->apply(&mp, out.pointW, in(0).point);
            break;

        case Op::Pushforward:
            allocate(n, out);
            n.mapping->applyJ(&mp, out.derivW, in(1).deriv);
            break;

        case Op::PreparePullbackDerivative:
            n.mapping->updateK(&mp, in(1).deriv);
            break;

        case Op::Value:
            out.scalar = n.scalarFunction->getPotentialEnergy(&mp, in(0).point);
            break;

        // ---- ops whose component method adds to its output (see accumulate) ----

        case Op::Pullback:
        case Op::PullbackDerivative:
        case Op::GradientDerivative:
        case Op::MetricProduct:
            allocate(n, out);
            clear();
            accumulate(n, out.derivW);
            break;

        case Op::Gradient:
            allocate(n, out);
            clear();
            accumulate(n, out.derivW); // the force, -g
            // TODO(fusion): absorb this negation into the consumers (e.g. Scale(-1, Gradient))
            for (auto* state : n.states)
            {
                const auto id = out.derivW.getId(state);
                state->vOp(&mp, id, core::ConstVecId::null(), id, -1.0);
            }
            break;
    }

    out.evaluated = true;
    if (isLinearizationOp(n.op))
    {
        out.linearized = true;
        m_componentLinearization[componentKey(n)] = &n;
    }
}

std::string Program::describe(const type::vector<NodePtr>& roots)
{
    const auto order = topologicalOrder(roots, true);
    std::unordered_map<const Node*, std::size_t> index;
    std::ostringstream oss;
    for (const Node* n : order)
    {
        const auto i = index.size();
        index[n] = i;
        oss << "task %" << i << " = " << n->label() << "(";
        for (std::size_t k = 0; k < n->inputs.size(); ++k)
        {
            oss << (k ? ", " : "") << "%" << index.at(n->inputs[k].get());
        }
        oss << ")";
        if (n->linearization)
        {
            oss << " after %" << index.at(n->linearization.get());
        }
        oss << "  ->  " << loweringOf(*n) << "\n";
    }
    return oss.str();
}

std::string Program::describe(const LinOp& op)
{
    if (op.isZero()) return "zero operator\n";
    return describe(type::vector<NodePtr>{ op.output() });
}

namespace
{

/// Component call of an op whose method adds to its output (must mirror Program::accumulate).
std::string accumulatingCall(const Node& n, const std::function<std::string(const NodePtr&)>& name,
                             const std::string& out)
{
    const auto in = [&](std::size_t i) { return name(n.inputs[i]); };
    const auto component = [](const core::objectmodel::Base* c) { return FormulaWriter::componentName(c); };
    const auto num = FormulaWriter::number;

    switch (n.op)
    {
        case Op::Pullback:
            return component(n.mapping) + ".applyJT(out: " + out + ", in: " + in(1) + ")";
        case Op::PullbackDerivative:
            return component(n.mapping) + ".applyDJT(out: " + out + ", childForce: " + in(1) + ")   with dx = "
                   + in(2) + ", f = " + in(1) + ", kFactor = 1";
        case Op::Gradient:
            return component(n.scalarFunction) + ".addForce(f: " + out + ", x: " + in(0) + ", v: " + in(1)
                   + ")   adds the force, i.e. -gradient";
        case Op::GradientDerivative:
            return component(n.scalarFunction) + ".addDForce(df: " + out + ", dx: " + in(2) + ", x: " + in(0)
                   + ", v: " + in(1) + ")   with kFactor = " + num(-n.factor) + ", bFactor = " + num(-n.factor2);
        case Op::MetricProduct:
            return component(n.metric) + ".addMDx(f: " + out + ", factor: 1)   with dx = " + in(1);
        default:
            return "?";
    }
}

/// Atomic operations of the lowering of a node (must mirror Program::execute). @p fused are the
/// terms of sums computed directly in the vector of their sum.
type::vector<std::string> atomicOperations(const Node& n, const std::function<std::string(const NodePtr&)>& name,
                                           const std::string& out, const std::unordered_set<const Node*>& fused)
{
    const auto in = [&](std::size_t i) { return name(n.inputs[i]); };
    const auto component = [](const core::objectmodel::Base* c) { return FormulaWriter::componentName(c); };
    const auto num = FormulaWriter::number;

    switch (n.op)
    {
        case Op::Variable:
        case Op::Constant:
            return {};
        case Op::Zero:
            return { "resetVec(" + out + ")" };
        case Op::Join:
        {
            std::string pieces;
            for (std::size_t i = 0; i < n.inputs.size(); ++i) pieces += (i ? ", " : "") + in(i);
            return { "(no operation: " + out + " refers to the vectors of " + pieces + ")" };
        }
        case Op::Sum:
        {
            if (n.space == Space::Scalar)
            {
                std::string terms;
                for (std::size_t i = 0; i < n.inputs.size(); ++i) terms += (i ? " + " : "") + in(i);
                return { out + " = " + terms };
            }
            type::vector<std::string> ops { "resetVec(" + out + ")" };
            bool hasForces = false;
            for (const auto& t : n.inputs)
            {
                if (fused.contains(t.get()) && t->op == Op::Gradient)
                {
                    ops.push_back(accumulatingCall(*t, name, out));
                    hasForces = true;
                }
            }
            if (hasForces) ops.push_back("vOp(" + out + " = -" + out + ")");
            for (const auto& t : n.inputs)
            {
                if (fused.contains(t.get()) && t->op != Op::Gradient) ops.push_back(accumulatingCall(*t, name, out));
            }
            for (const auto& t : n.inputs)
            {
                if (!fused.contains(t.get())) ops.push_back("vOp(" + out + " += " + name(t) + ")");
            }
            return ops;
        }
        case Op::Scale:
            if (n.space == Space::Scalar) return { out + " = " + num(n.factor) + " * " + in(0) };
            return { "vOp(" + out + " = " + num(n.factor) + " * " + in(0) + ")" };
        case Op::Retract:
            return { "vOp(" + out + " = " + in(0) + " + " + in(1) + ")" };
        case Op::Project:
            return { "vOp(" + out + " = " + in(0) + ")",
                     "projectResponse(" + out + ")   [the projective constraints on the states of " + out + "]" };

        case Op::Map:
            return { component(n.mapping) + ".apply(out: " + out + ", in: " + in(0) + ")" };
        case Op::Pushforward:
            return { component(n.mapping) + ".applyJ(out: " + out + ", in: " + in(1) + ")" };
        case Op::PreparePullbackDerivative:
            return { component(n.mapping) + ".updateK(childForce: " + in(1) + ")" };
        case Op::Value:
            return { out + " = " + component(n.scalarFunction) + ".getPotentialEnergy(x: " + in(0) + ")" };

        case Op::Pullback:
        case Op::PullbackDerivative:
        case Op::GradientDerivative:
        case Op::MetricProduct:
            return { "resetVec(" + out + ")", accumulatingCall(n, name, out) };
        case Op::Gradient:
            return { "resetVec(" + out + ")", accumulatingCall(n, name, out), "vOp(" + out + " = -" + out + ")" };
    }
    return { "?" };
}

/// Calls of component methods, as opposed to vector operations and scalar arithmetic.
bool isComponentCall(const std::string& op)
{
    for (const char* method : { ".apply(", ".applyJ(", ".applyJT(", ".updateK(", ".applyDJT(", ".getPotentialEnergy(",
                                ".addForce(", ".addDForce(", ".addMDx(", "projectResponse(" })
    {
        if (op.find(method) != std::string::npos) return true;
    }
    return false;
}

std::string executionPlanOf(const NodePtr& root, const std::string& rootName, const NodePtr& seed, const Graph& graph)
{
    const auto usage = graph.usage();
    const auto order = topologicalOrder({root}, true);

    // Steps of the evaluation by a new Program (mirrors Program::run and ensureLinearized):
    // - a node fusable into its sum is skipped: its sum computes it, in the vector of the sum;
    // - a linearization not done yet is executed just before the node needing it.
    std::unordered_set<const Node*> done, fused;
    type::vector<const Node*> steps;
    std::function<void(const Node*)> executeNode;
    std::function<void(const Node*)> ensureLinearized = [&](const Node* lin)
    {
        if (done.contains(lin)) return;
        if (lin->linearization) ensureLinearized(lin->linearization.get());
        executeNode(lin);
    };
    executeNode = [&](const Node* n)
    {
        if (n->op == Op::Sum && n->isField())
        {
            for (const auto& t : n->inputs)
            {
                if (done.contains(t.get()) || !fusableIntoSum(*t, usage)) continue;
                if (t->linearization) ensureLinearized(t->linearization.get());
                fused.insert(t.get());
                done.insert(t.get());
            }
        }
        done.insert(n);
        steps.push_back(n);
    };
    for (const Node* n : order)
    {
        if (done.contains(n)) continue;
        if (n != root.get() && fusableIntoSum(*n, usage)) continue;
        if (n->linearization) ensureLinearized(n->linearization.get());
        executeNode(n);
    }

    FormulaWriter writer(root, FormulaWriter::Naming::All, rootName,
                         [&](const Node* n) { return fused.contains(n); });
    const auto name = [&](const NodePtr& n) -> std::string
    {
        if (const auto* s = writer.nameOf(n.get())) return *s;
        if (n->op == Op::Variable) return FormulaWriter::variableName(*n);
        if (n->op == Op::Constant) return FormulaWriter::number(n->factor);
        return "?";
    };

    // inputs of the computation
    std::string inputs;
    for (const Node* n : order)
    {
        if (n->op != Op::Variable) continue;
        inputs += (inputs.empty() ? "" : ", ") + FormulaWriter::variableName(*n) + " (" + toString(n->space)
                  + (seed && n == seed.get() ? ", operator input" : "") + ")";
    }

    // steps depending on the seed (re-executed at each application of an operator)
    std::unordered_set<const Node*> dependsOnSeed;
    if (seed) dependsOnSeed.insert(seed.get());
    for (const Node* n : order)
    {
        for (const auto& i : n->inputs)
            if (dependsOnSeed.contains(i.get())) dependsOnSeed.insert(n);
    }

    std::ostringstream oss;
    oss << "Execution plan of " << rootName << "\n";
    oss << "  inputs: " << inputs << "\n";

    std::unordered_map<const Node*, int> stepOf;
    int step = 0, calls = 0, vectors = 0;
    for (const Node* n : steps)
    {
        if (n->op == Op::Variable || n->op == Op::Constant) continue;
        stepOf[n] = ++step;

        const auto* named = writer.nameOf(n);
        if (named && n->op != Op::Join) ++vectors;
        std::string header = named ? *named + " = " + writer.definition(*n) : writer.definition(*n);
        if (n->linearization && stepOf.contains(n->linearization.get()))
        {
            header += "   (uses the linearization of step " + std::to_string(stepOf.at(n->linearization.get())) + ")";
        }
        oss << (dependsOnSeed.contains(n) ? " *" : "  ") << std::setw(3) << step << ". " << header << "\n";

        for (const auto& op : atomicOperations(*n, name, named ? *named : std::string(), fused))
        {
            oss << "         " << op << "\n";
            if (isComponentCall(op)) ++calls;
        }
    }
    oss << "  " << step << " steps, " << calls << " component calls, " << vectors << " vectors";
    if (seed) oss << " ; '*': re-executed at each application of the operator";
    oss << "\n";
    return oss.str();
}

}  // namespace

std::string Program::executionPlan(const Scalar& s, const std::string& name)
{
    return executionPlanOf(s.node(), name, nullptr, *s.graph());
}

std::string Program::executionPlan(const Field& f, const std::string& name)
{
    return executionPlanOf(f.node(), name, nullptr, *f.graph());
}

std::string Program::executionPlan(const LinOp& op, const std::string& name)
{
    const std::string lhs = name + "(" + (op.seed() ? FormulaWriter::variableName(*op.seed()) : std::string("t")) + ")";
    if (op.isZero()) return "Execution plan of " + lhs + ": nothing (zero operator)\n";
    return executionPlanOf(op.output(), lhs, op.seed(), *op.graph());
}

}  // namespace sofa::simulation::expression
