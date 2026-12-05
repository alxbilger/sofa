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
#include <sofa/simulation/expression/impl/Compiler.h>
#include <sofa/simulation/expression/impl/Dependencies.h>
#include <sofa/simulation/expression/inspection/Formula.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>

#include <algorithm>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace sofa::simulation::expression
{

namespace
{

using Kind = Instruction::Kind;

/// Ops whose component method adds to its output vector.
bool accumulates(Op op)
{
    return op == Op::Pullback || op == Op::PullbackDerivative || op == Op::Gradient
        || op == Op::GradientDerivative || op == Op::MetricProduct;
}

/// Can the component method of @p op add coef * (its value)?
bool acceptsFactor(Op op, SReal coef)
{
    switch (op)
    {
        case Op::Gradient: return coef == 1 || coef == -1; // addForce adds -g (see emitCombination)
        case Op::Pullback: return coef == 1;               // applyJT has no factor
        default: return true;                              // kFactor, bFactor, factor of addMDx
    }
}

/// The linearization a Map or a Gradient prepares (see Node::linearization).
Linearization linearizationOf(const Node& n)
{
    if (n.op == Op::Map) return { n.mapping, 'J', &n };
    return { n.scalarFunction, 'G', &n };
}

bool dependsOn(const Node* n, const Node* variable, std::unordered_map<const Node*, bool>& memo)
{
    if (n == variable) return true;
    if (const auto it = memo.find(n); it != memo.end()) return it->second;
    bool result = n->linearization && dependsOn(n->linearization.get(), variable, memo);
    for (const auto& i : n->inputs) result = result || dependsOn(i.get(), variable, memo);
    return memo[n] = result;
}

/// What the application of an operator reads from its linearization.
struct OperatorParts
{
    sofa::type::vector<NodePtr> kept;           ///< values (not depending on the seed) read by the application
    sofa::type::vector<NodePtr> linearizations; ///< Maps and Gradients prepared for the application
    sofa::type::vector<const Node*> updateK;    ///< PullbackDerivatives: their mapping is prepared for their cotangent
};

std::unordered_set<const Node*> dependingOn(const NodePtr& root, const Node* seed)
{
    std::unordered_set<const Node*> result { seed };
    for (const Node* n : topologicalOrder({ root }, false))
    {
        for (const auto& i : n->inputs)
            if (result.contains(i.get())) result.insert(n);
    }
    return result;
}

OperatorParts partsOf(const Statement& linearize)
{
    const auto applied = dependingOn(linearize.value, linearize.target.get());
    OperatorParts parts;
    const auto addOnce = [](auto& list, const auto& item)
    {
        if (std::find(list.begin(), list.end(), item) == list.end()) list.push_back(item);
    };
    for (const Node* n : topologicalOrder({ linearize.value }, false))
    {
        if (!applied.contains(n) || n == linearize.target.get()) continue;
        for (const auto& i : n->inputs)
        {
            if (!applied.contains(i.get()) && i->op != Op::Variable) addOnce(parts.kept, i);
        }
        if (n->linearization) addOnce(parts.linearizations, n->linearization);
        if (n->op == Op::PullbackDerivative) addOnce(parts.updateK, n);
    }
    return parts;
}

/// A term of a linear combination: coef * node.
struct Term
{
    SReal coef;
    NodePtr node;
};

class Compiler
{
public:
    Compiler(const Statements& statements, const CompileOptions& options)
        : m_options(options)
    {
        m_plan.statements = statements;
        if (options.appliedSeed)
        {
            for (const auto& s : statements)
                for (const Node* n : dependingOn(s.value, options.appliedSeed)) m_applied.insert(n);
        }
        countUses();
        // the values computed in the vector of another one have no name
        m_names = std::make_unique<FormulaWriter>(rootsOf(statements), FormulaWriter::Naming::All,
                                                  [this](const Node* n) { return isAbsorbed(n); });
        for (const auto& s : statements)
        {
            describe(s);
            compileStatement(s);
        }
        repeatLinearizations();
        removeCopies();
        allocate();
    }

    Plan result() { return std::move(m_plan); }

private:
    static sofa::type::vector<NodePtr> rootsOf(const Statements& statements)
    {
        sofa::type::vector<NodePtr> roots;
        for (const auto& s : statements) roots.push_back(s.value);
        return roots;
    }

    /*********************************************************************************
     * Analysis
     *********************************************************************************/

    /// Counts the uses of each value in the plan, and finds the linearizations.
    void countUses()
    {
        std::unordered_set<const Node*> visited;
        std::function<void(const Node*)> visit = [&](const Node* n)
        {
            if (!visited.insert(n).second || isImported(n)) return;
            for (const auto& i : n->inputs)
            {
                ++m_uses[i.get()];
                m_user[i.get()] = n;
                visit(i.get());
            }
            if (n->linearization) visit(n->linearization.get());
        };
        const auto usedByStatement = [&](const NodePtr& n)
        {
            ++m_uses[n.get()];
            m_user[n.get()] = nullptr;
            visit(n.get());
        };

        for (const auto& s : m_plan.statements)
        {
            if (s.kind != Statement::Kind::Linearize)
            {
                usedByStatement(s.value);
                continue;
            }
            const auto parts = partsOf(s);
            for (const auto& k : parts.kept) usedByStatement(k);
            for (const auto& l : parts.linearizations) visit(l.get());
        }
    }

    /// When an operator is applied, what does not depend on its seed comes from its linearization.
    bool isImported(const Node* n) const
    {
        return m_options.appliedSeed && n->op != Op::Variable && !m_applied.contains(n);
    }

    /// Is @p n computed by the only node using it, in the vector of that node? This is the case of
    /// the terms of a linear combination (see emitCombination), of the scaled tangent of a
    /// retraction (x (+) a t is computed in one vOp), and of the field a projection projects in place.
    bool isAbsorbed(const Node* n) const
    {
        const auto uses = m_uses.find(n);
        if (uses == m_uses.end() || uses->second != 1 || !n->isField() || isImported(n)) return false;
        const Node* user = m_user.at(n);
        if (!user) return false; // used by a statement
        const bool combination = n->op == Op::Sum || n->op == Op::Scale || accumulates(n->op);
        if (user->op == Op::Sum || user->op == Op::Scale || user->op == Op::Project) return combination;
        return user->op == Op::Retract && n->op == Op::Scale && user->inputs[1].get() == n;
    }

    /*********************************************************************************
     * Emission: from nodes to instructions
     *********************************************************************************/

    void describe(const Statement& s)
    {
        FormulaWriter writer({ s.value }, FormulaWriter::Naming::Shared);
        std::string text;
        switch (s.kind)
        {
            case Statement::Kind::Assign:
                text = writer.print(*s.value, FormulaWriter::variableName(*s.target), " <- ");
                break;
            case Statement::Kind::Evaluate:
                text = writer.print(*s.value, nameOf(*s.value));
                break;
            case Statement::Kind::Linearize:
                text = "linearize " + writer.print(*s.value, "(" + FormulaWriter::variableName(*s.target) + ")", " -> ");
                break;
        }
        m_plan.descriptions.push_back(text);
    }

    void compileStatement(const Statement& s)
    {
        switch (s.kind)
        {
            case Statement::Kind::Evaluate:
                m_plan.results.push_back({ s.value.get(), emit(s.value) });
                break;

            case Statement::Kind::Assign:
            {
                const int target = variable(*s.target);
                const int value = emit(s.value);
                if (value != target) push({ Kind::VOp, s.target.get(), target, value });
                // points and tangents of the scene are pushed to the mapped states
                const bool propagate = s.target->space != Space::Cotangent && m_options.isSceneVariable
                                    && m_options.isSceneVariable(s.target.get());
                push({ propagate ? Kind::Propagate : Kind::Written, s.target.get(), target });
                forget(s.target.get());
                break;
            }

            case Statement::Kind::Linearize:
            {
                const auto parts = partsOf(s);
                for (const auto& l : parts.linearizations)
                {
                    prepare(l);
                    m_neededAtEnd.push_back(linearizationOf(*l));
                }
                for (const Node* p : parts.updateK)
                {
                    prepareK(*p);
                    m_neededAtEnd.push_back({ p->mapping, 'K', p->inputs[1].get() });
                }
                for (const auto& k : parts.kept)
                {
                    const int v = emit(k);
                    keep(v);
                    m_plan.exports.push_back({ k.get(), v });
                }
                break;
            }
        }
    }

    /// The vector (or the scalar) holding the value of @p n, after the instructions computing it.
    int emit(const NodePtr& n)
    {
        if (n->op == Op::Variable) return variable(*n);
        if (const auto it = m_value.find(n.get()); it != m_value.end()) return it->second;
        if (isImported(n.get())) return m_value[n.get()] = newVector(*n, Vector::Kind::Imported);

        const auto in = [&](std::size_t i) { return emit(n->inputs[i]); };
        int out = -1;
        switch (n->op)
        {
            case Op::Variable:
                break;
            case Op::Zero:
                out = newVector(*n);
                push({ Kind::Clear, n.get(), out });
                break;
            case Op::Constant:
                out = newScalar(*n);
                push({ Kind::SetScalar, n.get(), out, -1, -1, -1, n->factor });
                break;
            case Op::Join:
                out = join(*n);
                break;
            case Op::Sum:
            case Op::Scale:
                out = n->isField() ? emitCombination(n) : emitScalarCombination(n);
                break;
            case Op::Retract:
            {
                const NodePtr& t = n->inputs[1];
                const bool scaled = isAbsorbed(t.get()); // x (+) a t
                const int x = in(0);
                const int tv = emit(scaled ? t->inputs[0] : t);
                out = newVector(*n);
                push({ Kind::VOp, n.get(), out, x, tv, -1, scaled ? t->factor : 1 });
                break;
            }
            case Op::Project:
            {
                const NodePtr& u = n->inputs[0];
                if (isAbsorbed(u.get()))
                {
                    out = emitCombination(u, n.get()); // projected in place
                }
                else
                {
                    const int uv = emit(u);
                    out = newVector(*n);
                    push({ Kind::VOp, n.get(), out, uv });
                }
                push({ Kind::Project, n.get(), out });
                break;
            }
            case Op::SquaredNorm:
            {
                const int u = in(0);
                out = newScalar(*n);
                push({ Kind::SquaredNorm, n.get(), out, u });
                break;
            }
            case Op::Dot:
            {
                const int c = in(0);
                const int t = in(1);
                out = newScalar(*n);
                push({ Kind::Dot, n.get(), out, c, t });
                break;
            }
            case Op::Map:
            {
                const int x = in(0);
                out = newVector(*n);
                Instruction i { Kind::Apply, n.get(), out, x };
                i.prepares = linearizationOf(*n);
                push(i);
                break;
            }
            case Op::Pushforward:
            {
                prepare(n->linearization);
                const int t = in(1);
                out = newVector(*n);
                Instruction i { Kind::ApplyJ, n.get(), out, t };
                i.needs.assign({ linearizationOf(*n->linearization) });
                push(i);
                break;
            }
            case Op::Value:
            {
                const int y = in(0);
                out = newScalar(*n);
                push({ Kind::Energy, n.get(), out, y });
                break;
            }
            case Op::Pullback:
            case Op::PullbackDerivative:
            case Op::Gradient:
            case Op::GradientDerivative:
            case Op::MetricProduct:
                out = emitCombination(n);
                break;
        }
        m_value[n.get()] = out;
        return out;
    }

    /// Terms of the linear combination @p n: the sums and scales it absorbs are flattened.
    void collect(const NodePtr& n, SReal coef, sofa::type::vector<Term>& terms, bool isRoot) const
    {
        if ((isRoot || isAbsorbed(n.get())) && (n->op == Op::Sum || n->op == Op::Scale))
        {
            const SReal factor = n->op == Op::Scale ? n->factor : 1;
            for (const auto& i : n->inputs) collect(i, coef * factor, terms, false);
        }
        else if (!n->isZero())
        {
            terms.push_back({ coef, n });
        }
    }

    /**
     * A sum, a scale, or a call of a component adding to its output, alone: out = sum coef_i t_i.
     * The terms whose component adds to its output are called with out as output (out += t_i).
     * The other terms are computed first, and added with vOp.
     * @param owner the node whose vector is out (by default, n)
     */
    int emitCombination(const NodePtr& n, const Node* owner = nullptr)
    {
        sofa::type::vector<Term> terms;
        collect(n, 1, terms, true);
        const auto isCalled = [&](const Term& t)
        {
            return (t.node == n || isAbsorbed(t.node.get())) && accumulates(t.node->op)
                && acceptsFactor(t.node->op, t.coef)
                && !m_value.contains(t.node.get()); // e.g. a gradient already computed for a linearization
        };

        sofa::type::vector<std::pair<SReal, int>> computed;
        for (const auto& t : terms)
        {
            if (!isCalled(t)) computed.push_back({ t.coef, emit(t.node) });
        }

        const int out = newVector(owner ? *owner : *n);
        sofa::type::vector<std::pair<Term, Instruction>> calls;
        for (const auto& t : terms)
        {
            if (isCalled(t)) calls.push_back({ t, callOf(t, out) });
        }
        if (!calls.empty() || terms.empty()) push({ Kind::Clear, n.get(), out });

        // addForce adds -g: the gradients with +1 are added first, then out is negated
        const auto isGradient = [](const Term& t, SReal coef) { return t.node->op == Op::Gradient && t.coef == coef; };
        bool negate = false;
        for (const auto& [t, call] : calls)
        {
            if (isGradient(t, 1)) push(call);
            negate = negate || isGradient(t, 1);
        }
        if (negate) push({ Kind::VOp, n.get(), out, -1, out, -1, -1 });
        for (const auto& [t, call] : calls)
        {
            if (!isGradient(t, 1)) push(call);
        }

        for (std::size_t k = 0; k < computed.size(); ++k)
        {
            const auto [coef, v] = computed[k];
            if (!calls.empty() || k > 0)
            {
                push({ Kind::VOp, n.get(), out, out, v, -1, coef });            // out += coef v
            }
            else if (computed.size() > 1 && coef == 1)
            {
                const auto [coef2, v2] = computed[++k];
                push({ Kind::VOp, n.get(), out, v, v2, -1, coef2 });            // out = v + coef2 v2
            }
            else
            {
                push({ Kind::VOp, n.get(), out, -1, v, -1, coef });             // out = coef v
            }
        }
        return out;
    }

    /// The call of the component of @p t, adding t.coef * (value of t.node) into @p out. Its
    /// inputs, and the linearization of the component, are computed first.
    Instruction callOf(const Term& t, int out)
    {
        const Node& n = *t.node;
        if (n.linearization) prepare(n.linearization);
        const auto in = [&](std::size_t i) { return emit(n.inputs[i]); };

        Instruction i { Kind::Clear, &n, out };
        switch (n.op)
        {
            case Op::Pullback:
                i.kind = Kind::ApplyJT;
                i.a = in(1);
                i.needs.assign({ linearizationOf(*n.linearization) });
                break;
            case Op::PullbackDerivative:
                prepareK(n);
                i.kind = Kind::ApplyDJT;
                i.a = in(1);
                i.b = in(2);
                i.factor = t.coef;
                i.needs.assign({ linearizationOf(*n.linearization), { n.mapping, 'K', n.inputs[1].get() } });
                break;
            case Op::Gradient:
                i.kind = Kind::AddForce;
                i.a = in(0);
                i.b = in(1);
                i.prepares = linearizationOf(n);
                break;
            case Op::GradientDerivative:
                // SOFA signs: addDForce adds kFactor df/dx + bFactor df/dv, with f = -g
                i.kind = Kind::AddDForce;
                i.a = in(0);
                i.b = in(1);
                i.c = in(2);
                i.factor = -t.coef * n.factor;
                i.factor2 = -t.coef * n.factor2;
                i.needs.assign({ linearizationOf(*n.linearization) });
                break;
            case Op::MetricProduct:
                // BaseMass has no point argument: the metric is the one of the current state
                i.kind = Kind::AddMDx;
                i.b = in(1);
                i.factor = t.coef;
                break;
            default:
                throw std::logic_error("expression: " + n.label() + " does not add to its output");
        }
        return i;
    }

    int emitScalarCombination(const NodePtr& n)
    {
        sofa::type::vector<Term> terms;
        collect(n, 1, terms, true);
        SReal constant = 0;
        sofa::type::vector<std::pair<SReal, int>> computed;
        for (const auto& t : terms)
        {
            if (t.node->op == Op::Constant) constant += t.coef * t.node->factor;
            else computed.push_back({ t.coef, emit(t.node) });
        }
        const int out = newScalar(*n);
        push({ Kind::SetScalar, n.get(), out, -1, -1, -1, constant });
        for (const auto& [coef, s] : computed) push({ Kind::AddScalar, n.get(), out, s, -1, -1, coef });
        return out;
    }

    /// Makes the component of @p l (a Map or a Gradient) hold this linearization.
    void prepare(const NodePtr& l)
    {
        if (m_prepared.contains(linearizationOf(*l)) || isImported(l.get())) return;
        if (l->op == Op::Map || m_uses[l.get()] > 0)
        {
            emit(l); // its value is needed: the call computing it prepares the component
            return;
        }
        // only the call is needed, not the value
        const int scratch = newVector(*l);
        push({ Kind::Clear, l.get(), scratch });
        Instruction i { Kind::AddForce, l.get(), scratch, emit(l->inputs[0]), emit(l->inputs[1]) };
        i.prepares = linearizationOf(*l);
        push(i);
    }

    /// Makes the mapping of @p pullbackDerivative hold the linearization for its cotangent.
    void prepareK(const Node& pullbackDerivative)
    {
        const NodePtr& c = pullbackDerivative.inputs[1];
        const Linearization l { pullbackDerivative.mapping, 'K', c.get() };
        if (m_prepared.contains(l) || isImported(c.get())) return;
        Instruction i { Kind::UpdateK, &pullbackDerivative, -1, emit(c) };
        i.prepares = l;
        push(i);
    }

    /// After an assignment: the values depending on the variable must be computed again.
    void forget(const Node* variable)
    {
        std::unordered_map<const Node*, bool> memo;
        std::erase_if(m_value, [&](const auto& entry) { return dependsOn(entry.first, variable, memo); });
        std::erase_if(m_prepared, [&](const Linearization& l) { return dependsOn(l.node, variable, memo); });
        for (const auto& [node, v] : m_plan.exports)
        {
            if (dependsOn(node, variable, memo))
            {
                throw std::logic_error("expression: '" + variable->name + "' is assigned after the linearization of an "
                                       "operator depending on it: linearize after the assignment");
            }
        }
    }

    void push(const Instruction& i)
    {
        m_plan.instructions.push_back(i);
        if (i.prepares.component) m_prepared.insert(i.prepares);
    }

    /*********************************************************************************
     * Vectors
     *********************************************************************************/

    std::string nameOf(const Node& n)
    {
        if (n.op == Op::Variable) return FormulaWriter::variableName(n);
        if (n.op == Op::Constant) return FormulaWriter::number(n.factor);
        if (const auto* name = m_names->nameOf(&n)) return *name;
        return "tmp";
    }

    int newVector(const Node& n, Vector::Kind kind = Vector::Kind::Temporary)
    {
        Vector v;
        v.kind = kind;
        v.point = n.space == Space::Point;
        v.states = n.states;
        v.name = nameOf(n);
        v.definition = n.op == Op::Variable ? v.name : m_names->definition(n);
        v.node = &n;
        v.slots.assign(n.states.size(), -1);
        m_plan.vectors.push_back(v);
        return static_cast<int>(m_plan.vectors.size()) - 1;
    }

    int newScalar(const Node& n)
    {
        m_plan.scalarNames.push_back(nameOf(n));
        return static_cast<int>(m_plan.nbScalars++);
    }

    int variable(const Node& n)
    {
        if (const auto it = m_variables.find(&n); it != m_variables.end()) return it->second;
        return m_variables[&n] = newVector(n, Vector::Kind::Variable);
    }

    /// Fields on different states, seen as one field: no storage, one vector per state.
    int join(const Node& n)
    {
        const int out = newVector(n, Vector::Kind::Join);
        for (auto* state : n.states)
        {
            for (const auto& piece : n.inputs)
            {
                if (!std::binary_search(piece->states.begin(), piece->states.end(), state)) continue;
                int v = emit(piece);
                if (m_plan.vectors[v].kind == Vector::Kind::Join) // nested join: the vector of this state
                {
                    const auto& inner = m_plan.vectors[v];
                    v = inner.pieces[std::lower_bound(inner.states.begin(), inner.states.end(), state) - inner.states.begin()];
                }
                m_plan.vectors[out].pieces.push_back(v);
            }
        }
        return out;
    }

    /// The vector @p v is read after the plan (by the application of an operator).
    void keep(int v)
    {
        auto& vector = m_plan.vectors[v];
        if (vector.kind == Vector::Kind::Temporary) vector.kind = Vector::Kind::Kept;
        if (vector.kind == Vector::Kind::Join)
            for (const int piece : sofa::type::vector<int>(vector.pieces)) keep(piece);
    }

    /// The vectors holding the values of @p v (itself, or its pieces if it is a join).
    sofa::type::vector<int> storageOf(int v) const
    {
        const auto& vector = m_plan.vectors[v];
        return vector.kind == Vector::Kind::Join ? vector.pieces : sofa::type::vector<int>{ v };
    }

    bool touches(const Instruction& i, int v) const
    {
        for (const int operand : i.vectors())
            for (const int s : storageOf(operand))
                if (s == v) return true;
        return false;
    }

    /*********************************************************************************
     * Passes
     *********************************************************************************/

    /// Repeats the call preparing a linearization, if another call of the component happened
    /// in between.
    void repeatLinearizations()
    {
        std::map<std::pair<const void*, char>, const Node*> held;
        sofa::type::vector<Instruction> code;
        const auto ensure = [&](const Linearization& l)
        {
            const auto it = held.find({ l.component, l.what });
            if (it == held.end()) // prepared before the plan
            {
                if (std::find(m_plan.requirements.begin(), m_plan.requirements.end(), l) == m_plan.requirements.end())
                    m_plan.requirements.push_back(l);
                return;
            }
            if (it->second == l.node) return;

            // the last call preparing it, again (in a scratch vector)
            const auto last = std::find_if(code.rbegin(), code.rend(), [&](const Instruction& i) { return i.prepares == l; });
            if (last == code.rend()) throw std::logic_error("expression: a linearization is used but never prepared");
            auto again = *last;
            if (again.kind != Kind::UpdateK)
            {
                Vector scratch = m_plan.vectors[again.out];
                scratch.kind = Vector::Kind::Temporary;
                scratch.name += "'";
                m_plan.vectors.push_back(scratch);
                again.out = static_cast<int>(m_plan.vectors.size()) - 1;
                if (again.kind == Kind::AddForce) code.push_back({ Kind::Clear, again.node, again.out });
            }
            code.push_back(again);
            it->second = l.node;
        };

        for (const auto& i : m_plan.instructions)
        {
            for (const auto& l : i.needs) ensure(l);
            code.push_back(i);
            if (i.prepares.component) held[{ i.prepares.component, i.prepares.what }] = i.prepares.node;
        }
        for (const auto& l : m_neededAtEnd) ensure(l);
        m_plan.instructions = std::move(code);
    }

    /// A temporary copied into a vector, and not used afterwards, is computed in that vector.
    void removeCopies()
    {
        auto& code = m_plan.instructions;
        const auto& vectors = m_plan.vectors;
        const auto isPiece = [&](int v)
        {
            return std::any_of(vectors.begin(), vectors.end(), [v](const Vector& j)
                { return std::find(j.pieces.begin(), j.pieces.end(), v) != j.pieces.end(); });
        };

        for (std::size_t i = 0; i < code.size(); ++i)
        {
            const Instruction copy = code[i];
            if (copy.kind != Kind::VOp || copy.a < 0 || copy.b >= 0) continue;
            const int from = copy.a, to = copy.out;
            const auto& f = vectors[from];
            const auto& t = vectors[to];
            if (f.kind != Vector::Kind::Temporary || isPiece(from) || f.states != t.states || f.point != t.point
                || (t.kind != Vector::Kind::Temporary && t.kind != Vector::Kind::Variable))
            {
                continue;
            }
            bool usedAfter = false;
            for (std::size_t j = i + 1; j < code.size() && !usedAfter; ++j) usedAfter = touches(code[j], from);
            if (usedAfter) continue;

            // from is written first by code[first]; to must not be used in between, except by
            // code[first] if it is a vOp reading to element by element (to = to + k b, to = k to)
            std::size_t first = 0;
            while (!touches(code[first], from)) ++first;
            bool safe = true;
            for (std::size_t j = first; j < i && safe; ++j)
            {
                const auto& w = code[j];
                const bool elementwise = j == first && w.kind == Kind::VOp && w.out == from && (w.b != to || w.a < 0);
                safe = !touches(w, to) || elementwise;
            }
            if (!safe) continue;

            for (std::size_t j = first; j < i; ++j)
            {
                for (int* operand : { &code[j].out, &code[j].a, &code[j].b, &code[j].c })
                    if (*operand == from) *operand = to;
            }
            code.erase(code.begin() + static_cast<std::ptrdiff_t>(i));
            --i;
        }
    }

    /// Gives each temporary, on each of its states, the first vector of the state which is free
    /// during its life (from its first to its last use).
    void allocate()
    {
        std::map<int, std::pair<std::size_t, std::size_t>> lives; // vector -> first and last uses
        for (std::size_t i = 0; i < m_plan.instructions.size(); ++i)
        {
            for (const int operand : m_plan.instructions[i].vectors())
            {
                for (const int v : storageOf(operand))
                {
                    if (m_plan.vectors[v].kind != Vector::Kind::Temporary) continue;
                    const auto [it, isNew] = lives.insert({ v, { i, i } });
                    it->second.second = i;
                }
            }
        }
        sofa::type::vector<std::pair<std::pair<std::size_t, std::size_t>, int>> byStart;
        for (const auto& [v, life] : lives) byStart.push_back({ life, v });
        std::sort(byStart.begin(), byStart.end());

        // per state (and kind of vector), the last use of each vector of the pool
        std::map<std::pair<const void*, bool>, sofa::type::vector<std::size_t>> busyUntil;
        for (const auto& [life, v] : byStart)
        {
            auto& vector = m_plan.vectors[v];
            for (std::size_t k = 0; k < vector.states.size(); ++k)
            {
                auto& pool = busyUntil[{ vector.states[k], vector.point }];
                std::size_t slot = 0;
                while (slot < pool.size() && pool[slot] >= life.first) ++slot;
                if (slot == pool.size()) pool.push_back(0);
                pool[slot] = life.second;
                vector.slots[k] = static_cast<int>(slot);
            }
        }
    }

    CompileOptions m_options;
    std::unique_ptr<FormulaWriter> m_names; ///< names of the vectors
    Plan m_plan;

    std::unordered_set<const Node*> m_applied;         ///< nodes depending on the applied seed
    std::unordered_map<const Node*, int> m_uses;       ///< number of uses of each value
    std::unordered_map<const Node*, const Node*> m_user; ///< a node using it (nullptr: a statement)

    std::unordered_map<const Node*, int> m_value;      ///< vector (or scalar) of the values computed
    std::unordered_map<const Node*, int> m_variables;  ///< vector of the variables
    std::set<Linearization> m_prepared;                ///< linearizations prepared, still valid
    sofa::type::vector<Linearization> m_neededAtEnd;   ///< linearizations of the Linearize statements
};

}  // namespace

Plan compile(const Statements& statements, const CompileOptions& options)
{
    Plan plan = Compiler(statements, options).result();
    plan.dependencies = dependenciesOf(plan, options);
    return plan;
}

}  // namespace sofa::simulation::expression
