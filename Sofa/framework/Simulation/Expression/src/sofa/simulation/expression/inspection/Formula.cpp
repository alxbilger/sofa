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
#include <sstream>

namespace sofa::simulation::expression
{

namespace
{

/// The name of the state of the node, if it lives on a single state.
std::string nameOfTheSingleState(const Node& node)
{
    return node.states.size() == 1 ? node.states.front()->getName() : std::string();
}

/// "" for a factor 1, "2*" otherwise.
std::string factorPrefix(SReal factor)
{
    return factor == 1 ? std::string() : FormulaWriter::number(factor) + "*";
}

}  // namespace


/*****************************************************************************************
 * Formulas of the expressions
 *****************************************************************************************/

std::string formula(const Scalar& scalar, const std::string& name)
{
    return FormulaWriter({ scalar.node() }, FormulaWriter::Naming::Shared).print(*scalar.node(), name);
}

std::string formula(const Field& field, const std::string& name)
{
    return FormulaWriter({ field.node() }, FormulaWriter::Naming::Shared).print(*field.node(), name);
}

std::string formula(const LinearOperator& linearOperator, const std::string& name)
{
    const std::string seedName = linearOperator.seed() ? FormulaWriter::variableName(*linearOperator.seed()) : std::string("t");
    const std::string leftHandSide = name + "(" + seedName + ")";

    if (linearOperator.isZero())
    {
        return leftHandSide + " = 0\n";
    }
    return FormulaWriter({ linearOperator.output() }, FormulaWriter::Naming::Shared).print(*linearOperator.output(), leftHandSide);
}


/*****************************************************************************************
 * FormulaWriter
 *****************************************************************************************/

FormulaWriter::FormulaWriter(const type::vector<NodePtr>& roots, Naming naming, std::function<bool(const Node*)> isNeverNamed)
    : m_naming(naming)
    , m_isNeverNamed(std::move(isNeverNamed))
{
    const auto order = topologicalOrder(roots, naming == Naming::All);

    // the names of the variables are taken
    for (const Node* node : order)
    {
        if (node->operation == Operation::Variable)
        {
            m_usedNames.insert(variableName(*node));
        }
        for (const auto& input : node->inputs)
        {
            ++m_numberOfUses[input.get()];
        }
    }

    // the nodes are named after their inputs, so that a name can be built from the names of the inputs
    for (const Node* node : order)
    {
        const bool isRoot = std::any_of(roots.begin(), roots.end(), [node](const NodePtr& root) { return root.get() == node; });
        if (!isRoot || naming == Naming::All)
        {
            giveANameIfNeeded(*node);
        }
    }
}

std::string FormulaWriter::print(const Node& root, const std::string& leftHandSide, const std::string& equals)
{
    // the named nodes used by the root, in dependency order
    type::vector<const Node*> namedNodes;
    for (const Node* node : topologicalOrder({ NodePtr(NodePtr(), &root) }, false))
    {
        if (node != &root && nameOf(node))
        {
            namedNodes.push_back(node);
        }
    }

    std::ostringstream text;
    text << leftHandSide << equals << definition(root) << "\n";

    if (namedNodes.empty())
    {
        return text.str();
    }

    std::size_t widthOfTheNames = 0;
    for (const Node* node : namedNodes)
    {
        widthOfTheNames = std::max(widthOfTheNames, m_names.at(node).size());
    }

    text << "  where\n";
    for (const Node* node : namedNodes)
    {
        const auto& name = m_names.at(node);
        text << "    " << name << std::string(widthOfTheNames - name.size(), ' ') << " = " << definition(*node) << "\n";
    }
    return text.str();
}

const std::string* FormulaWriter::nameOf(const Node* node) const
{
    const auto named = m_names.find(node);
    return named == m_names.end() ? nullptr : &named->second;
}

std::string FormulaWriter::nameOrFormula(const Node& node)
{
    if (const auto* name = nameOf(&node))
    {
        return *name;
    }
    if (node.operation == Operation::Variable)
    {
        return variableName(node);
    }
    return definition(node);
}

std::string FormulaWriter::definition(const Node& node)
{
    return formulaOf(node).text;
}

std::string FormulaWriter::componentName(const core::objectmodel::Base* component)
{
    if (!component)
    {
        return "?";
    }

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
    if (value == 0)
    {
        return "0"; // no "-0"
    }

    std::ostringstream text;
    text << value;
    return text.str();
}


/*****************************************************************************************
 * Naming
 *****************************************************************************************/

void FormulaWriter::giveANameIfNeeded(const Node& node)
{
    if (m_isNeverNamed && m_isNeverNamed(&node))
    {
        return;
    }

    const std::string state = nameOfTheSingleState(node);

    switch (node.operation)
    {
        case Operation::Variable:
        case Operation::Constant:
            return; // printed by their name, or their value

        case Operation::Zero:
            if (m_naming == Naming::All) // a vector in the execution
            {
                m_names[&node] = state.empty() ? nameAfterTheSpace(node) : uniqueName("zero_" + state);
            }
            return;

        case Operation::Map:
            // y = phi(x): named after the state
            m_names[&node] = state.empty() ? nameAfterTheSpace(node) : uniqueName(state);
            return;

        case Operation::Pushforward:
        {
            // dx_y = J_phi(x) dx: named after the tangent and the state
            const Node& tangent = *node.inputs[1];
            std::string tangentName;
            if (tangent.operation == Operation::Variable)
            {
                tangentName = variableName(tangent);
            }
            else if (const auto* name = nameOf(&tangent))
            {
                tangentName = *name;
            }

            const bool canBeNamedAfterTheTangent = !tangentName.empty() && !state.empty();
            m_names[&node] = canBeNamedAfterTheTangent ? uniqueName(tangentName + "_" + state) : nameAfterTheSpace(node);
            return;
        }

        case Operation::Gradient:
            if (m_naming == Naming::All || m_numberOfUses[&node] >= 2)
            {
                m_names[&node] = uniqueName("g_" + componentName(node.scalarFunction));
            }
            return;

        default:
            break;
    }

    const bool isShared = m_numberOfUses[&node] >= 2 && node.operation != Operation::Scale && node.operation != Operation::Join;
    if (m_naming == Naming::All || isShared)
    {
        m_names[&node] = nameAfterTheSpace(node);
    }
}

/// p1, t1, c1, s1 for a point, a tangent, a cotangent, a scalar.
std::string FormulaWriter::nameAfterTheSpace(const Node& node)
{
    std::string prefix;
    switch (node.space)
    {
        case Space::Point:     prefix = "p"; break;
        case Space::Tangent:   prefix = "t"; break;
        case Space::Cotangent: prefix = "c"; break;
        case Space::Scalar:    prefix = "s"; break;
    }
    return uniqueName(prefix + std::to_string(++m_numberOfNamesWithPrefix[prefix]));
}

std::string FormulaWriter::uniqueName(std::string name)
{
    while (m_usedNames.contains(name))
    {
        name += "'";
    }
    m_usedNames.insert(name);
    return name;
}


/*****************************************************************************************
 * Formulas of the nodes
 *****************************************************************************************/

/// The name of the input, or its formula (in parentheses if it binds less than @p minimumPrecedence).
std::string FormulaWriter::inputText(const NodePtr& input, Precedence minimumPrecedence)
{
    if (const auto* name = nameOf(input.get()))
    {
        return *name;
    }
    if (input->operation == Operation::Variable)
    {
        return variableName(*input);
    }

    const Formula formula = formulaOf(*input);
    return formula.precedence < minimumPrecedence ? "(" + formula.text + ")" : formula.text;
}

/// "y" or "y; r": the point, and the rate if it is not zero.
std::string FormulaWriter::pointAndRate(const Node& node)
{
    std::string text = inputText(node.inputs[0], Sum);
    if (!node.inputs[1]->isZero())
    {
        text += "; " + inputText(node.inputs[1], Sum);
    }
    return text;
}

FormulaWriter::Formula FormulaWriter::formulaOf(const Node& node)
{
    switch (node.operation)
    {
        case Operation::Variable: return { variableName(node), Atom };
        case Operation::Zero:     return { "0", Atom };
        case Operation::Constant: return { number(node.factor), Atom };

        case Operation::Join:
        {
            std::string text = "join(";
            for (std::size_t position = 0; position < node.inputs.size(); ++position)
            {
                text += (position == 0 ? "" : ", ") + inputText(node.inputs[position], Sum);
            }
            return { text + ")", Atom };
        }

        case Operation::Sum:
        {
            // a - b rather than a + -1*b
            std::string text;
            for (std::size_t position = 0; position < node.inputs.size(); ++position)
            {
                const NodePtr& term = node.inputs[position];
                const bool isSubtracted = term->operation == Operation::Scale && term->factor < 0 && !nameOf(term.get());
                const std::string termText = isSubtracted ? factorPrefix(-term->factor) + inputText(term->inputs[0], Product)
                                                          : inputText(term, Sum);

                if (position == 0)
                {
                    text = isSubtracted ? "-" + termText : termText;
                }
                else
                {
                    text += (isSubtracted ? " - " : " + ") + termText;
                }
            }
            return { text, Sum };
        }

        case Operation::Scale:
            if (node.factor == -1)
            {
                return { "-" + inputText(node.inputs[0], Product), Product };
            }
            return { number(node.factor) + "*" + inputText(node.inputs[0], Product), Product };

        case Operation::Retract:
            return { inputText(node.inputs[0], Product) + " (+) " + inputText(node.inputs[1], Product), Sum };

        case Operation::Project:
            return { "P " + inputText(node.inputs[0], Application), Application };

        case Operation::SquaredNorm:
            return { "|" + inputText(node.inputs[0], Sum) + "|^2", Atom };

        case Operation::Dot:
            return { "<" + inputText(node.inputs[0], Sum) + ", " + inputText(node.inputs[1], Sum) + ">", Atom };

        case Operation::Map:
            return { componentName(node.mapping) + "(" + inputText(node.inputs[0], Sum) + ")", Atom };

        case Operation::Pushforward:
            return { "J_" + componentName(node.mapping) + "(" + inputText(node.inputs[0], Sum) + ") "
                         + inputText(node.inputs[1], Application),
                     Application };

        case Operation::Pullback:
            return { "J_" + componentName(node.mapping) + "(" + inputText(node.inputs[0], Sum) + ")^T "
                         + inputText(node.inputs[1], Application),
                     Application };

        case Operation::PullbackDerivative:
            return { "dJ_" + componentName(node.mapping) + "(" + inputText(node.inputs[0], Sum) + ")^T["
                         + inputText(node.inputs[1], Sum) + "] " + inputText(node.inputs[2], Application),
                     Application };

        case Operation::Value:
            return { componentName(node.scalarFunction) + "(" + pointAndRate(node) + ")", Atom };

        case Operation::Gradient:
            return { "grad " + componentName(node.scalarFunction) + "(" + pointAndRate(node) + ")", Atom };

        case Operation::GradientDerivative:
        {
            std::string operatorName;
            if (node.factor == 1 && node.secondFactor == 0)
            {
                operatorName = "hess ";
            }
            else if (node.factor == 0 && node.secondFactor == 1)
            {
                operatorName = "d_r grad ";
            }
            else
            {
                operatorName = "(" + factorPrefix(node.factor) + "hess + " + factorPrefix(node.secondFactor) + "d_r grad) ";
            }
            return { operatorName + componentName(node.scalarFunction) + "(" + pointAndRate(node) + ") "
                         + inputText(node.inputs[2], Application),
                     Application };
        }

        case Operation::MetricProduct:
            return { "M_" + componentName(node.metric) + "(" + inputText(node.inputs[0], Sum) + ") "
                         + inputText(node.inputs[1], Application),
                     Application };
    }
    return { "?", Atom };
}

}  // namespace sofa::simulation::expression
