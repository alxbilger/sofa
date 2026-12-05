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
#include <sofa/simulation/expression/inspection/Formula.h>

#include <sofa/core/BaseMapping.h>
#include <sofa/core/behavior/BaseForceField.h>
#include <sofa/core/behavior/BaseMass.h>
#include <sofa/core/behavior/BaseMechanicalState.h>

#include <algorithm>
#include <functional>
#include <sstream>

namespace sofa::simulation::expression
{

std::string FormulaWriter::componentName(const core::objectmodel::Base* component)
{
    if (!component) return "?";
    const auto& name = component->getName();
    return (name.empty() || name == "unnamed") ? component->getClassName() : name;
}

std::string FormulaWriter::variableName(const Node& variable)
{
    const auto hash = variable.name.find('#');
    return hash == std::string::npos ? variable.name : variable.name.substr(0, hash);
}

std::string FormulaWriter::number(SReal value)
{
    if (value == 0) return "0"; // no "-0"
    std::ostringstream oss;
    oss << value;
    return oss.str();
}

FormulaWriter::FormulaWriter(const type::vector<NodePtr>& roots, Naming naming,
                             std::function<bool(const Node*)> inlined)
    : m_naming(naming), m_inlined(std::move(inlined))
{
    const auto order = topologicalOrder(roots, naming == Naming::All);
    for (const Node* n : order)
    {
        if (n->operation == Operation::Variable) m_used.insert(variableName(*n));
        for (const auto& i : n->inputs) ++m_uses[i.get()];
    }
    for (const Node* n : order)
    {
        const bool isRoot = std::any_of(roots.begin(), roots.end(), [n](const NodePtr& r) { return r.get() == n; });
        if (!isRoot || naming == Naming::All) nameIfNeeded(*n);
    }
}

const std::string* FormulaWriter::nameOf(const Node* n) const
{
    const auto it = m_names.find(n);
    return it == m_names.end() ? nullptr : &it->second;
}

std::string FormulaWriter::definition(const Node& n)
{
    return expression(n).first;
}

std::string FormulaWriter::nameOrFormula(const Node& n)
{
    if (const auto* name = nameOf(&n)) return *name;
    if (n.operation == Operation::Variable) return variableName(n);
    return definition(n);
}

std::string FormulaWriter::print(const Node& root, const std::string& lhs, const std::string& equals)
{
    // the named nodes used by the root, in dependency order
    type::vector<const Node*> definitions;
    for (const Node* n : topologicalOrder({ NodePtr(NodePtr(), &root) }, false))
    {
        if (n != &root && nameOf(n)) definitions.push_back(n);
    }

    std::ostringstream oss;
    oss << lhs << equals << definition(root) << "\n";
    if (!definitions.empty())
    {
        std::size_t width = 0;
        for (const Node* n : definitions) width = std::max(width, m_names.at(n).size());
        oss << "  where\n";
        for (const Node* n : definitions)
        {
            const auto& name = m_names.at(n);
            oss << "    " << name << std::string(width - name.size(), ' ') << " = " << definition(*n) << "\n";
        }
    }
    return oss.str();
}

std::string FormulaWriter::unique(std::string name)
{
    while (m_used.contains(name)) name += "'";
    m_used.insert(name);
    return name;
}

void FormulaWriter::nameIfNeeded(const Node& n)
{
    if (m_inlined && m_inlined(&n)) return;
    const auto singleState = [&]() -> std::string
    {
        return n.states.size() == 1 ? n.states.front()->getName() : std::string();
    };
    const auto bySpace = [&]()
    {
        const char* prefix = n.space == Space::Point ? "p" : n.space == Space::Tangent ? "t"
                           : n.space == Space::Cotangent ? "c" : "s";
        return unique(prefix + std::to_string(++m_counters[prefix]));
    };

    switch (n.operation)
    {
        case Operation::Variable: case Operation::Constant:
            return; // printed by their name, or their value
        case Operation::Zero:
            if (m_naming == Naming::All) // a vector in the execution
            {
                const auto state = singleState();
                m_names[&n] = state.empty() ? bySpace() : unique("zero_" + state);
            }
            return;
        case Operation::Map:
        {
            const auto state = singleState();
            m_names[&n] = state.empty() ? bySpace() : unique(state);
            return;
        }
        case Operation::Pushforward:
        {
            const Node* t = n.inputs[1].get();
            std::string base;
            if (t->operation == Operation::Variable) base = variableName(*t);
            else if (const auto* tn = nameOf(t)) base = *tn;
            const auto state = singleState();
            m_names[&n] = (base.empty() || state.empty()) ? bySpace() : unique(base + "_" + state);
            return;
        }
        case Operation::Gradient:
            if (m_naming == Naming::All || m_uses[&n] >= 2)
                m_names[&n] = unique("g_" + componentName(n.scalarFunction));
            return;
        default:
            break;
    }

    if (m_naming == Naming::All)
    {
        m_names[&n] = bySpace();
    }
    else if (m_uses[&n] >= 2 && n.operation != Operation::Scale && n.operation != Operation::Join)
    {
        m_names[&n] = bySpace(); // shared sub-expression
    }
}

std::string FormulaWriter::ref(const NodePtr& input, Precedence minPrecedence)
{
    if (const auto* name = nameOf(input.get())) return *name;
    if (input->operation == Operation::Variable) return variableName(*input);
    const auto [text, precedence] = expression(*input);
    return precedence < minPrecedence ? "(" + text + ")" : text;
}

std::string FormulaWriter::arguments(const Node& n)
{
    std::string args = ref(n.inputs[0], Sum);
    if (!n.inputs[1]->isZero()) args += "; " + ref(n.inputs[1], Sum);
    return args;
}

std::pair<std::string, FormulaWriter::Precedence> FormulaWriter::expression(const Node& n)
{
    const auto mapping = [&] { return componentName(n.mapping); };
    const auto psi = [&] { return componentName(n.scalarFunction); };

    switch (n.operation)
    {
        case Operation::Variable: return { variableName(n), Atom };
        case Operation::Zero: return { "0", Atom };
        case Operation::Constant: return { number(n.factor), Atom };

        case Operation::Join:
        {
            std::string s = "join(";
            for (std::size_t i = 0; i < n.inputs.size(); ++i) s += (i ? ", " : "") + ref(n.inputs[i], Sum);
            return { s + ")", Atom };
        }
        case Operation::Sum:
        {
            std::string s;
            for (std::size_t i = 0; i < n.inputs.size(); ++i)
            {
                const auto& term = n.inputs[i];
                const bool negative = term->operation == Operation::Scale && term->factor < 0 && !nameOf(term.get());
                std::string t;
                if (negative)
                {
                    const SReal a = -term->factor;
                    t = (a == 1 ? "" : number(a) + "*") + ref(term->inputs[0], Product);
                }
                else
                {
                    t = ref(term, Sum);
                }
                s += i == 0 ? (negative ? "-" + t : t) : (negative ? " - " : " + ") + t;
            }
            return { s, Sum };
        }
        case Operation::Scale:
            if (n.factor == -1) return { "-" + ref(n.inputs[0], Product), Product };
            return { number(n.factor) + "*" + ref(n.inputs[0], Product), Product };
        case Operation::Retract:
            return { ref(n.inputs[0], Product) + " (+) " + ref(n.inputs[1], Product), Sum };
        case Operation::Project:
            return { "P " + ref(n.inputs[0], Application), Application };
        case Operation::SquaredNorm:
            return { "|" + ref(n.inputs[0], Sum) + "|^2", Atom };
        case Operation::Dot:
            return { "<" + ref(n.inputs[0], Sum) + ", " + ref(n.inputs[1], Sum) + ">", Atom };

        case Operation::Map:
            return { mapping() + "(" + ref(n.inputs[0], Sum) + ")", Atom };
        case Operation::Pushforward:
            return { "J_" + mapping() + "(" + ref(n.inputs[0], Sum) + ") " + ref(n.inputs[1], Application), Application };
        case Operation::Pullback:
            return { "J_" + mapping() + "(" + ref(n.inputs[0], Sum) + ")^T " + ref(n.inputs[1], Application), Application };
        case Operation::PullbackDerivative:
            return { "dJ_" + mapping() + "(" + ref(n.inputs[0], Sum) + ")^T[" + ref(n.inputs[1], Sum) + "] "
                     + ref(n.inputs[2], Application), Application };

        case Operation::Value:
            return { psi() + "(" + arguments(n) + ")", Atom };
        case Operation::Gradient:
            return { "grad " + psi() + "(" + arguments(n) + ")", Atom };
        case Operation::GradientDerivative:
        {
            std::string operatorName;
            if (n.factor == 1 && n.secondFactor == 0) operatorName = "hess ";
            else if (n.factor == 0 && n.secondFactor == 1) operatorName = "d_r grad ";
            else
            {
                const auto times = [](SReal f) { return f == 1 ? std::string() : number(f) + "*"; };
                operatorName = "(" + times(n.factor) + "hess + " + times(n.secondFactor) + "d_r grad) ";
            }
            return { operatorName + psi() + "(" + arguments(n) + ") " + ref(n.inputs[2], Application), Application };
        }
        case Operation::MetricProduct:
            return { "M_" + componentName(n.metric) + "(" + ref(n.inputs[0], Sum) + ") " + ref(n.inputs[1], Application), Application };
    }
    return { "?", Atom };
}

std::string formula(const Scalar& s, const std::string& name)
{
    return FormulaWriter({ s.node() }, FormulaWriter::Naming::Shared).print(*s.node(), name);
}

std::string formula(const Field& f, const std::string& name)
{
    return FormulaWriter({ f.node() }, FormulaWriter::Naming::Shared).print(*f.node(), name);
}

std::string formula(const LinearOperator& linearOperator, const std::string& name)
{
    const std::string lhs = name + "(" + (linearOperator.seed() ? FormulaWriter::variableName(*linearOperator.seed()) : std::string("t")) + ")";
    if (linearOperator.isZero()) return lhs + " = 0\n";
    return FormulaWriter({ linearOperator.output() }, FormulaWriter::Naming::Shared).print(*linearOperator.output(), lhs);
}

}  // namespace sofa::simulation::expression
