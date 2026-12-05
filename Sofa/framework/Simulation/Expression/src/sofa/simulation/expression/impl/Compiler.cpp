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

#include <algorithm>
#include <map>
#include <memory>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace sofa::simulation::expression
{

namespace
{

using Action = Task::Action;

/// A term of a sum: a node, and its coefficient in the sum.
struct Term
{
    const Node* node;
    SReal coefficient;
};

/**
 * Is this node a sum, or a call of a component which adds to its output vector? Such a node, if
 * it is used only once, has no vector of its own: it is added into the vector of its user.
 */
bool isAddedIntoAVector(const Node& node)
{
    if (!node.isField())
    {
        return false;
    }

    switch (node.operation)
    {
        case Operation::Sum:
        case Operation::Scale:
        case Operation::Pullback:
        case Operation::PullbackDerivative:
        case Operation::Gradient:
        case Operation::GradientDerivative:
        case Operation::MetricProduct:
            return true;

        default:
            return false;
    }
}

/**
 * Can the call of the component add the term with this coefficient, directly into the output?
 * addForce adds the force -g, and applyJT adds J^T c, without a factor. The other calls take a
 * factor.
 */
bool acceptsTheCoefficient(const Node& term, SReal coefficient)
{
    switch (term.operation)
    {
        case Operation::Gradient:
            return coefficient == -1;

        case Operation::Pullback:
            return coefficient == 1;

        default:
            return true;
    }
}

/// The component which keeps data computed at the node: the mapping of a Map, the force field of a Gradient.
const void* componentPreparedBy(const Node& node)
{
    if (node.operation == Operation::Map)
    {
        return node.mapping;
    }
    return node.scalarFunction;
}

/// The variables the value of the node depends on (through its inputs and its linearization).
sofa::type::vector<const Node*> variablesOf(const Node& node)
{
    const NodePtr withoutOwnership(NodePtr(), &node);

    sofa::type::vector<const Node*> variables;
    for (const Node* used : topologicalOrder({ withoutOwnership }, true))
    {
        if (used->operation == Operation::Variable)
        {
            variables.push_back(used);
        }
    }
    return variables;
}

/// The nodes of the expression which depend on the variable, and the variable itself.
std::unordered_set<const Node*> nodesDependingOn(const NodePtr& expression, const Node* variable)
{
    std::unordered_set<const Node*> result { variable };

    for (const Node* node : topologicalOrder({ expression }, false))
    {
        for (const auto& input : node->inputs)
        {
            if (result.contains(input.get()))
            {
                result.insert(node);
            }
        }
    }

    return result;
}

/// Does the value of the node depend on one of the variables (through its inputs or its linearization)?
bool dependsOnOneOf(const Node& node, const sofa::type::vector<const Node*>& variables,
                    std::unordered_map<const Node*, bool>& alreadyKnown)
{
    if (std::find(variables.begin(), variables.end(), &node) != variables.end())
    {
        return true;
    }

    const auto known = alreadyKnown.find(&node);
    if (known != alreadyKnown.end())
    {
        return known->second;
    }

    bool result = node.linearization && dependsOnOneOf(*node.linearization, variables, alreadyKnown);
    for (const auto& input : node.inputs)
    {
        result = result || dependsOnOneOf(*input, variables, alreadyKnown);
    }

    alreadyKnown[&node] = result;
    return result;
}


/*****************************************************************************************
 * The compiler: from the statements to the tasks
 *****************************************************************************************/

class Compiler
{
public:
    Compiler(const Statements& statements, const CompileOptions& options);

    Plan takePlan() { return std::move(m_plan); }

private:
    // The translation of the statements
    void translateAssignment(const Statement& assignment);
    void translateEvaluation(const Statement& evaluation);
    void translateLinearization(const Statement& linearization);

    // The translation of the nodes: the heart of the compiler
    int valueOf(const Node& node, int destination = -1);
    void computeSumInto(const Node& sum, int output);
    void computeTheInputsOf(const Node& call);
    void addComponentCallInto(const Node& call, int output, SReal coefficient);
    int scalarValueOf(const Node& node);
    void addScalarInto(const Node& node, int output, SReal coefficient);

    // The data the components keep from one call to the next
    void prepareComponent(const Node& mapOrGradient);
    void prepareGeometricStiffness(const Node& pullbackDerivative);

    // The vectors
    int newVector(const Node& node, Vector::Storage storage, const std::string& suffix = "");
    int newScalar(const Node& node);
    int vectorOfVariable(const Node& variable);
    int joinOf(const Node& join);
    int importedValueOf(const Node& node);
    void keepTheValueOf(const Node& node);

    // Helpers
    void addTask(const Task& task) { m_plan.tasks.push_back(task); }
    void collectTerms(const Node& node, SReal coefficient, bool expand, sofa::type::vector<Term>& terms) const;
    bool hasNoVectorOfItsOwn(const Node& node) const;
    bool isImported(const Node& node) const;
    bool shareTheirVector(const Node& variable, const Node& otherVariable) const;
    bool isStoredIn(int vector, int variableVector) const;
    bool readsTheVectorOf(const NodePtr& value, const Node& variable) const;
    void forgetTheValuesDependingOn(const Node& variable);
    void countUses();
    std::string describe(const Statement& statement) const;
    std::string nameOf(const Node& node) const;
    void recordTheComponentStatesAtTheEnd();

    const CompileOptions m_options;
    Plan m_plan;

    /// For the printouts: the names of the nodes which have a vector.
    std::unique_ptr<FormulaWriter> m_names;

    /// How many nodes (or statements) use the value of each node.
    std::unordered_map<const Node*, int> m_numberOfUses;

    /// The sums, and the calls of components adding to their output, used only once, by a sum, a
    /// scale or a projection: they are added into the vector of their user (see countUses).
    std::unordered_set<const Node*> m_addedIntoTheirUser;

    /// The vector (or the scalar) holding the value of each node computed so far.
    std::unordered_map<const Node*, int> m_computedValues;

    /// The node each component is prepared for (see prepareComponent). nullptr: no longer valid.
    std::map<const void*, const Node*> m_componentPreparedFor;

    /// The cotangent each mapping has its geometric stiffness prepared for. nullptr: no longer valid.
    std::map<const void*, const Node*> m_geometricStiffnessPreparedFor;

    /// When the plan applies an operator: the nodes depending on its seed (the others are imported).
    std::unordered_set<const Node*> m_nodesDependingOnTheSeed;
};


Compiler::Compiler(const Statements& statements, const CompileOptions& options)
    : m_options(options)
{
    m_plan.statements = statements;

    if (options.appliedSeed)
    {
        for (const auto& statement : statements)
        {
            for (const Node* node : nodesDependingOn(statement.value, options.appliedSeed))
            {
                m_nodesDependingOnTheSeed.insert(node);
            }
        }
    }

    countUses();

    // The vectors are named for the printouts. The nodes added into the vector of another node have no name.
    sofa::type::vector<NodePtr> values;
    for (const auto& statement : statements)
    {
        values.push_back(statement.value);
    }
    m_names = std::make_unique<FormulaWriter>(values, FormulaWriter::Naming::All,
                                              [this](const Node* node) { return hasNoVectorOfItsOwn(*node); });

    for (const auto& statement : m_plan.statements)
    {
        m_plan.descriptions.push_back(describe(statement));

        switch (statement.kind)
        {
            case Statement::Kind::Assign:
                translateAssignment(statement);
                break;

            case Statement::Kind::Evaluate:
                translateEvaluation(statement);
                break;

            case Statement::Kind::Linearize:
                translateLinearization(statement);
                break;
        }
    }

    // The operators linearized by the plan must still be linearized at its end, even if a later
    // statement called their components at another point.
    for (const auto& statement : m_plan.statements)
    {
        if (statement.kind == Statement::Kind::Linearize)
        {
            translateLinearization(statement);
        }
    }

    recordTheComponentStatesAtTheEnd();
}


/*****************************************************************************************
 * The translation of the statements
 *****************************************************************************************/

void Compiler::translateAssignment(const Statement& assignment)
{
    const Node& variable = *assignment.target;
    const Node& value = *assignment.value;
    const int target = vectorOfVariable(variable);

    // The value is computed directly in the vector of the variable, unless it reads this vector
    // (e.g. x <- x (+) dx): it is then computed in another vector, and copied.
    const bool canBeComputedInPlace = value.states == variable.states && !readsTheVectorOf(assignment.value, variable);
    const int computed = valueOf(value, canBeComputedInPlace ? target : -1);
    if (computed != target)
    {
        addTask({ Action::CombineVectors, &variable, target, { computed, -1 } });
    }

    // The positions and the velocities of the scene are pushed to the mapped states
    const bool isInTheScene = m_options.isSceneVariable && m_options.isSceneVariable(&variable);
    if (isInTheScene && variable.space != Space::Cotangent)
    {
        addTask({ Action::PropagateToMappedStates, &variable, target });
    }

    forgetTheValuesDependingOn(variable);
    if (computed == target)
    {
        m_computedValues[&value] = target;
    }
}

void Compiler::translateEvaluation(const Statement& evaluation)
{
    const Node& scalar = *evaluation.value;
    m_plan.evaluatedScalars.push_back({ &scalar, valueOf(scalar) });
}

/**
 * Linearizing an operator prepares what its application needs, so that applying it calls only the
 * methods depending on its seed (e.g. addDForce, applyJ), and not the ones preparing them (addForce,
 * apply):
 * - the data of the components: Jacobians, stiffnesses, geometric stiffnesses;
 * - the values which do not depend on the seed: they are kept in vectors read by the application.
 */
void Compiler::translateLinearization(const Statement& linearization)
{
    const Node* seed = linearization.target.get();
    const auto dependingOnTheSeed = nodesDependingOn(linearization.value, seed);

    for (const Node* node : topologicalOrder({ linearization.value }, false))
    {
        if (node == seed || !dependingOnTheSeed.contains(node))
        {
            continue;
        }

        for (const auto& input : node->inputs)
        {
            if (!dependingOnTheSeed.contains(input.get()))
            {
                keepTheValueOf(*input);
            }
        }

        if (node->linearization)
        {
            prepareComponent(*node->linearization);
        }

        if (node->operation == Operation::PullbackDerivative)
        {
            prepareGeometricStiffness(*node);
        }
    }
}


/*****************************************************************************************
 * The translation of the nodes
 *
 * Each node is either
 * - computed into its own vector: valueOf;
 * - or, if it is a sum or a call of a component adding to its output, and it is used only once,
 *   added into the vector of its user: computeSumInto, then addComponentCallInto.
 *****************************************************************************************/

/**
 * The vector (or the scalar) holding the value of the node, computed by new tasks if needed.
 * @param destination the vector where to compute it, if possible (-1: a new vector)
 */
int Compiler::valueOf(const Node& node, int destination)
{
    if (node.operation == Operation::Variable)
    {
        return vectorOfVariable(node);
    }

    const auto computed = m_computedValues.find(&node);
    if (computed != m_computedValues.end())
    {
        return computed->second;
    }

    if (isImported(node))
    {
        return importedValueOf(node);
    }

    if (!node.isField())
    {
        return scalarValueOf(node);
    }

    if (node.operation == Operation::Join)
    {
        return joinOf(node);
    }

    const int output = destination >= 0 ? destination : newVector(node, Vector::Storage::Temporary);

    switch (node.operation)
    {
        case Operation::Zero:
        {
            addTask({ Action::SetToZero, &node, output });
            break;
        }

        case Operation::Retract:
        {
            // x (+) a t is one operation on vectors: x + a t. The factor a of a scaled tangent,
            // used only here, is taken by this operation.
            const Node& tangent = *node.inputs[1];
            const bool takeTheFactor = tangent.operation == Operation::Scale && hasNoVectorOfItsOwn(tangent);

            const int point = valueOf(*node.inputs[0]);
            const int tangentVector = valueOf(takeTheFactor ? *tangent.inputs[0] : tangent);
            const SReal factor = takeTheFactor ? tangent.factor : 1;

            addTask({ Action::CombineVectors, &node, output, { point, tangentVector }, factor });
            break;
        }

        case Operation::Project:
        {
            // The projection is applied in place: on its input computed in the output vector (if
            // it is a sum used only here), or on a copy of its input.
            const Node& projected = *node.inputs[0];
            if (hasNoVectorOfItsOwn(projected))
            {
                computeSumInto(projected, output);
            }
            else
            {
                const int copied = valueOf(projected);
                addTask({ Action::CombineVectors, &node, output, { copied, -1 } });
            }

            addTask({ Action::ProjectResponse, &node, output });
            break;
        }

        case Operation::Map:
        {
            // y = phi(x). The mapping keeps its Jacobian at x.
            const int point = valueOf(*node.inputs[0]);

            addTask({ Action::Apply, &node, output, { point } });
            m_componentPreparedFor[node.mapping] = &node;
            break;
        }

        case Operation::Pushforward:
        {
            // J t, with the Jacobian computed by apply
            const int tangent = valueOf(*node.inputs[1]);
            prepareComponent(*node.linearization);

            addTask({ Action::ApplyJ, &node, output, { tangent } });
            break;
        }

        default:
        {
            // A sum, or a call of a component adding to its output
            computeSumInto(node, output);
            break;
        }
    }

    m_computedValues[&node] = output;
    return output;
}

/**
 * output = the value of the sum (or of the call of a component adding to its output).
 *
 * The calls of components used only by the sum add directly into the output; the other terms
 * are computed in their own vector first, and added. A call which can add its term only with
 * the opposite sign (e.g. addForce adds -g, while the sum has +g) is made first, and the output
 * is negated before the other terms are added.
 */
void Compiler::computeSumInto(const Node& sum, int output)
{
    sofa::type::vector<Term> terms;
    collectTerms(sum, 1, true, terms);

    const auto isAComponentCall = [&](const Term& term) { return term.node == &sum || hasNoVectorOfItsOwn(*term.node); };

    // 1. The inputs of the terms, computed before the output is written
    for (const Term& term : terms)
    {
        if (isAComponentCall(term))
        {
            computeTheInputsOf(*term.node);
        }
        else
        {
            valueOf(*term.node);
        }
    }

    // 2. The calls adding their term with the opposite sign, then the others
    sofa::type::vector<Term> addedWithTheOppositeSign;
    sofa::type::vector<Term> addedAfterwards;
    for (const Term& term : terms)
    {
        const bool needsTheOppositeSign = isAComponentCall(term)
                                          && !acceptsTheCoefficient(*term.node, term.coefficient)
                                          && acceptsTheCoefficient(*term.node, -term.coefficient);
        if (needsTheOppositeSign)
        {
            addedWithTheOppositeSign.push_back(term);
        }
        else
        {
            addedAfterwards.push_back(term);
        }
    }

    // 3. The terms. The output is set to zero before the first call adding to it; a first term
    //    which is a vector is copied into it instead.
    bool outputHasAValue = false;

    for (const Term& term : addedWithTheOppositeSign)
    {
        if (!outputHasAValue)
        {
            addTask({ Action::SetToZero, &sum, output });
            outputHasAValue = true;
        }
        addComponentCallInto(*term.node, output, -term.coefficient);
    }

    if (!addedWithTheOppositeSign.empty())
    {
        addTask({ Action::CombineVectors, &sum, output, { -1, output }, -1 });
    }

    // A sum starting with two vectors, u + a w, is one operation on vectors
    std::size_t firstTermLeft = 0;
    const bool startsWithTwoVectors = !outputHasAValue
                                      && addedAfterwards.size() >= 2
                                      && !isAComponentCall(addedAfterwards[0])
                                      && !isAComponentCall(addedAfterwards[1])
                                      && addedAfterwards[0].coefficient == 1;
    if (startsWithTwoVectors)
    {
        const int firstVector = valueOf(*addedAfterwards[0].node);
        const int secondVector = valueOf(*addedAfterwards[1].node);
        addTask({ Action::CombineVectors, &sum, output, { firstVector, secondVector }, addedAfterwards[1].coefficient });

        outputHasAValue = true;
        firstTermLeft = 2;
    }

    for (std::size_t position = firstTermLeft; position < addedAfterwards.size(); ++position)
    {
        const Term& term = addedAfterwards[position];
        if (isAComponentCall(term))
        {
            if (!outputHasAValue)
            {
                addTask({ Action::SetToZero, &sum, output });
            }
            addComponentCallInto(*term.node, output, term.coefficient);
        }
        else
        {
            const int value = valueOf(*term.node);
            const int addedTo = outputHasAValue ? output : -1;
            addTask({ Action::CombineVectors, term.node, output, { addedTo, value }, term.coefficient });
        }
        outputHasAValue = true;
    }

    if (!outputHasAValue)
    {
        addTask({ Action::SetToZero, &sum, output });
    }
}

/// Computes what the call of a component reads: its input vectors, and the data the component prepares.
void Compiler::computeTheInputsOf(const Node& call)
{
    for (std::size_t position = 0; position < call.inputs.size(); ++position)
    {
        // addMDx reads the mass of the current state: it does not need the point
        const bool isUnusedPoint = call.operation == Operation::MetricProduct && position == 0;
        if (!isUnusedPoint)
        {
            valueOf(*call.inputs[position]);
        }
    }

    if (call.linearization)
    {
        prepareComponent(*call.linearization);
    }

    if (call.operation == Operation::PullbackDerivative)
    {
        prepareGeometricStiffness(call);
    }
}

/// output += coefficient * (the value of a call of a component adding to its output)
void Compiler::addComponentCallInto(const Node& call, int output, SReal coefficient)
{
    switch (call.operation)
    {
        case Operation::Gradient:
        {
            // addForce adds the force f = -g. With another coefficient than -1, the force is
            // computed in a vector of its own, and then added with the right coefficient.
            // The force field keeps its stiffness at this point.
            const int point = valueOf(*call.inputs[0]);
            const int rate = valueOf(*call.inputs[1]);

            if (coefficient == -1)
            {
                addTask({ Action::AddForce, &call, output, { point, rate } });
            }
            else
            {
                const int force = newVector(call, Vector::Storage::Temporary, "_force");
                addTask({ Action::SetToZero, &call, force });
                addTask({ Action::AddForce, &call, force, { point, rate } });
                addTask({ Action::CombineVectors, &call, output, { output, force }, -coefficient });
            }

            m_componentPreparedFor[call.scalarFunction] = &call;
            break;
        }

        case Operation::GradientDerivative:
        {
            // addDForce adds (kFactor K + bFactor B) t, with the stiffness K = -dg/dy and the
            // damping B = -dg/dr computed by addForce
            const int point = valueOf(*call.inputs[0]);
            const int rate = valueOf(*call.inputs[1]);
            const int tangent = valueOf(*call.inputs[2]);
            prepareComponent(*call.linearization);

            const SReal kFactor = -coefficient * call.factor;
            const SReal bFactor = -coefficient * call.secondFactor;
            addTask({ Action::AddDForce, &call, output, { point, rate, tangent }, kFactor, bFactor });
            break;
        }

        case Operation::Pullback:
        {
            // applyJT adds J^T c. With another coefficient than 1, J^T c is computed in a vector
            // of its own, and then added with the right coefficient.
            const int cotangent = valueOf(*call.inputs[1]);
            prepareComponent(*call.linearization);

            if (coefficient == 1)
            {
                addTask({ Action::ApplyJT, &call, output, { cotangent } });
            }
            else
            {
                const int pulledBack = newVector(call, Vector::Storage::Temporary);
                addTask({ Action::SetToZero, &call, pulledBack });
                addTask({ Action::ApplyJT, &call, pulledBack, { cotangent } });
                addTask({ Action::CombineVectors, &call, output, { output, pulledBack }, coefficient });
            }
            break;
        }

        case Operation::PullbackDerivative:
        {
            // the geometric stiffness of the mapping, for the cotangent c, applied to t
            const int cotangent = valueOf(*call.inputs[1]);
            const int tangent = valueOf(*call.inputs[2]);
            prepareComponent(*call.linearization);
            prepareGeometricStiffness(call);

            addTask({ Action::ApplyDJT, &call, output, { cotangent, tangent }, coefficient });
            break;
        }

        case Operation::MetricProduct:
        {
            // addMDx has no point argument: the mass is the one of the current state
            const int tangent = valueOf(*call.inputs[1]);

            addTask({ Action::AddMDx, &call, output, { tangent }, coefficient });
            break;
        }

        default:
            throw std::logic_error("expression: " + call.label() + " is not a call adding to its output");
    }
}

int Compiler::scalarValueOf(const Node& node)
{
    const int output = newScalar(node);

    switch (node.operation)
    {
        case Operation::Constant:
        {
            addTask({ Action::SetScalar, &node, output, {}, node.factor });
            break;
        }

        case Operation::Sum:
        {
            addTask({ Action::SetScalar, &node, output, {}, 0 });
            for (const auto& term : node.inputs)
            {
                addScalarInto(*term, output, 1);
            }
            break;
        }

        case Operation::Scale:
        {
            addTask({ Action::SetScalar, &node, output, {}, 0 });
            addScalarInto(*node.inputs[0], output, node.factor);
            break;
        }

        case Operation::SquaredNorm:
        {
            const int field = valueOf(*node.inputs[0]);
            addTask({ Action::SquaredNorm, &node, output, { field } });
            break;
        }

        case Operation::Dot:
        {
            const int cotangent = valueOf(*node.inputs[0]);
            const int tangent = valueOf(*node.inputs[1]);
            addTask({ Action::Dot, &node, output, { cotangent, tangent } });
            break;
        }

        case Operation::Value:
        {
            const int point = valueOf(*node.inputs[0]);
            addTask({ Action::GetPotentialEnergy, &node, output, { point } });
            break;
        }

        default:
            throw std::logic_error("expression: no translation for the scalar " + node.label());
    }

    m_computedValues[&node] = output;
    return output;
}

/// output += coefficient * (the value of the scalar node). A sum used only here is added term by term.
void Compiler::addScalarInto(const Node& node, int output, SReal coefficient)
{
    const bool isUsedOnlyHere = hasNoVectorOfItsOwn(node);

    if (node.operation == Operation::Sum && isUsedOnlyHere)
    {
        for (const auto& term : node.inputs)
        {
            addScalarInto(*term, output, coefficient);
        }
        return;
    }

    if (node.operation == Operation::Scale && isUsedOnlyHere)
    {
        addScalarInto(*node.inputs[0], output, coefficient * node.factor);
        return;
    }

    const int value = valueOf(node);
    addTask({ Action::AddScalar, &node, output, { value }, coefficient });
}


/*****************************************************************************************
 * The data the components keep from one call to the next
 *
 * A mapping computes its Jacobian in apply; a force field computes its stiffness in addForce.
 * The methods applying them (applyJ, applyJT, applyDJT, addDForce) need the component to be
 * prepared at the right point. The compiler follows what each component is prepared for, and
 * calls it again when needed.
 *****************************************************************************************/

/// Makes the component hold the data computed at the node: a Map (mapping) or a Gradient (force field).
void Compiler::prepareComponent(const Node& mapOrGradient)
{
    const void* component = componentPreparedBy(mapOrGradient);

    const auto prepared = m_componentPreparedFor.find(component);
    if (prepared != m_componentPreparedFor.end() && prepared->second == &mapOrGradient)
    {
        return;
    }

    // When the plan applies an operator, the linearization of the operator prepared it
    if (isImported(mapOrGradient))
    {
        auto& required = m_plan.requiredComponentStates;
        const bool alreadyRequired = std::any_of(required.begin(), required.end(),
            [&](const ComponentState& state) { return state.preparedFor == &mapOrGradient; });

        if (!alreadyRequired)
        {
            required.push_back({ component, false, &mapOrGradient, variablesOf(mapOrGradient) });
        }
        return;
    }

    // Computing its value calls the component, which prepares it
    const bool isMap = mapOrGradient.operation == Operation::Map;
    const bool valueIsNeeded = isMap || m_numberOfUses.contains(&mapOrGradient);
    if (valueIsNeeded && !m_computedValues.contains(&mapOrGradient))
    {
        valueOf(mapOrGradient);
        return;
    }

    // Otherwise (its value is not needed, or the component was called at another point since
    // then), the component is called again, with an output vector of its own
    const int point = valueOf(*mapOrGradient.inputs[0]);
    const int unusedOutput = newVector(mapOrGradient, Vector::Storage::Temporary);

    if (isMap)
    {
        addTask({ Action::Apply, &mapOrGradient, unusedOutput, { point } });
    }
    else
    {
        const int rate = valueOf(*mapOrGradient.inputs[1]);
        addTask({ Action::SetToZero, &mapOrGradient, unusedOutput });
        addTask({ Action::AddForce, &mapOrGradient, unusedOutput, { point, rate } });
    }

    m_componentPreparedFor[component] = &mapOrGradient;
}

/// Makes the mapping hold its geometric stiffness for the cotangent of the PullbackDerivative.
void Compiler::prepareGeometricStiffness(const Node& pullbackDerivative)
{
    const void* mapping = pullbackDerivative.mapping;
    const Node& cotangent = *pullbackDerivative.inputs[1];

    const auto prepared = m_geometricStiffnessPreparedFor.find(mapping);
    if (prepared != m_geometricStiffnessPreparedFor.end() && prepared->second == &cotangent)
    {
        return;
    }

    // When the plan applies an operator, the linearization of the operator prepared it
    if (isImported(cotangent))
    {
        auto& required = m_plan.requiredComponentStates;
        const bool alreadyRequired = std::any_of(required.begin(), required.end(),
            [&](const ComponentState& state) { return state.isGeometricStiffness && state.preparedFor == &cotangent; });

        if (!alreadyRequired)
        {
            required.push_back({ mapping, true, &cotangent, variablesOf(cotangent) });
        }
        return;
    }

    const int force = valueOf(cotangent);
    addTask({ Action::UpdateK, &pullbackDerivative, -1, { force } });
    m_geometricStiffnessPreparedFor[mapping] = &cotangent;
}


/*****************************************************************************************
 * The vectors
 *****************************************************************************************/

int Compiler::newVector(const Node& node, Vector::Storage storage, const std::string& suffix)
{
    Vector vector;
    vector.storage = storage;
    vector.isPoint = node.space == Space::Point;
    vector.states = node.states;
    vector.node = &node;
    vector.slots.assign(node.states.size(), -1);
    vector.name = nameOf(node) + suffix;
    vector.definition = node.operation == Operation::Variable ? vector.name : m_names->definition(node);

    m_plan.vectors.push_back(vector);
    return static_cast<int>(m_plan.vectors.size()) - 1;
}

int Compiler::newScalar(const Node& node)
{
    m_plan.scalarNames.push_back(nameOf(node));
    return static_cast<int>(m_plan.scalarNames.size()) - 1;
}

int Compiler::vectorOfVariable(const Node& variable)
{
    const auto known = m_computedValues.find(&variable);
    if (known != m_computedValues.end())
    {
        return known->second;
    }

    const int vector = newVector(variable, Vector::Storage::Variable);
    m_computedValues[&variable] = vector;
    return vector;
}

/// Fields on different states, seen as one field: no storage, the vector of each piece on its states.
int Compiler::joinOf(const Node& join)
{
    const int output = newVector(join, Vector::Storage::Join);

    for (auto* state : join.states)
    {
        for (const auto& piece : join.inputs)
        {
            const bool isOnThisState = std::binary_search(piece->states.begin(), piece->states.end(), state);
            if (!isOnThisState)
            {
                continue;
            }

            int pieceVector = valueOf(*piece);

            // a join of joins: the vector of the inner join on this state
            const Vector& inner = m_plan.vectors[pieceVector];
            if (inner.storage == Vector::Storage::Join)
            {
                const auto position = std::lower_bound(inner.states.begin(), inner.states.end(), state) - inner.states.begin();
                pieceVector = inner.pieces[position];
            }

            m_plan.vectors[output].pieces.push_back(pieceVector);
        }
    }

    m_computedValues[&join] = output;
    return output;
}

/// A value read from the linearization of the applied operator.
int Compiler::importedValueOf(const Node& node)
{
    const int vector = newVector(node, Vector::Storage::Imported);

    m_plan.importedValues.push_back({ &node, vector, variablesOf(node) });
    m_computedValues[&node] = vector;
    return vector;
}

/// The value of the node is kept after the plan, for the plans applying an operator.
void Compiler::keepTheValueOf(const Node& node)
{
    const bool isRecomputedByTheApplication = !node.isField()
                                              || node.operation == Operation::Variable
                                              || node.operation == Operation::Zero;
    if (isRecomputedByTheApplication)
    {
        return;
    }

    if (node.operation == Operation::Join)
    {
        for (const auto& piece : node.inputs)
        {
            keepTheValueOf(*piece);
        }
        return;
    }

    auto& kept = m_plan.keptValues;
    const bool alreadyKept = std::any_of(kept.begin(), kept.end(), [&](const KeptValue& value) { return value.node == &node; });
    if (alreadyKept)
    {
        return;
    }

    // A temporary vector becomes a vector of this plan only. A value computed in the vector of
    // a variable is copied: the variable can change before the operator is applied.
    int vector = valueOf(node);
    if (m_plan.vectors[vector].storage == Vector::Storage::Temporary)
    {
        m_plan.vectors[vector].storage = Vector::Storage::Kept;
    }
    else if (m_plan.vectors[vector].storage != Vector::Storage::Kept)
    {
        const int copy = newVector(node, Vector::Storage::Kept);
        addTask({ Action::CombineVectors, &node, copy, { vector, -1 } });
        vector = copy;
    }

    kept.push_back({ &node, vector, variablesOf(node) });
}


/*****************************************************************************************
 * Helpers
 *****************************************************************************************/

/**
 * The terms of a sum, with their coefficients. With @p expand, a sum (or a scale) gives its terms,
 * expanded too if they are sums with no vector of their own. Any other node is one term.
 */
void Compiler::collectTerms(const Node& node, SReal coefficient, bool expand, sofa::type::vector<Term>& terms) const
{
    if (node.isZero() || coefficient == 0)
    {
        return;
    }

    if (expand && node.operation == Operation::Sum)
    {
        for (const auto& term : node.inputs)
        {
            collectTerms(*term, coefficient, hasNoVectorOfItsOwn(*term), terms);
        }
        return;
    }

    if (expand && node.operation == Operation::Scale)
    {
        const Node& scaled = *node.inputs[0];
        collectTerms(scaled, coefficient * node.factor, hasNoVectorOfItsOwn(scaled), terms);
        return;
    }

    terms.push_back({ &node, coefficient });
}

/// Is the node added into the vector of its only user (a sum, a scale, a projection), instead of being computed in its own vector?
bool Compiler::hasNoVectorOfItsOwn(const Node& node) const
{
    return m_addedIntoTheirUser.contains(&node) && !isImported(node) && !m_computedValues.contains(&node);
}

/// When the plan applies an operator: is the value of the node read from the linearization of the operator?
bool Compiler::isImported(const Node& node) const
{
    const bool isRecomputed = !node.isField()
                              || node.operation == Operation::Variable
                              || node.operation == Operation::Join
                              || node.operation == Operation::Zero;

    return m_options.appliedSeed && !isRecomputed && !m_nodesDependingOnTheSeed.contains(&node);
}

/// Are the two variables the same storage: the same variable, or bound to the same vector of the scene (e.g. x and position)?
bool Compiler::shareTheirVector(const Node& variable, const Node& otherVariable) const
{
    if (&variable == &otherVariable)
    {
        return true;
    }

    if (!m_options.sceneVectorOf || variable.space != otherVariable.space)
    {
        return false;
    }

    for (auto* state : variable.states)
    {
        const core::VecId vector = m_options.sceneVectorOf(&variable, state);
        const core::VecId otherVector = m_options.sceneVectorOf(&otherVariable, state);
        if (!vector.isNull() && vector.getType() == otherVector.getType() && vector.getIndex() == otherVector.getIndex())
        {
            return true;
        }
    }
    return false;
}

/// Is the vector the vector of the variable, or a join with a piece in it?
bool Compiler::isStoredIn(int vector, int variableVector) const
{
    const auto& pieces = m_plan.vectors[vector].pieces;
    return vector == variableVector || std::find(pieces.begin(), pieces.end(), variableVector) != pieces.end();
}

/// Does computing the value read the vector of the variable: through a variable sharing it, or a
/// value already computed and stored in it?
bool Compiler::readsTheVectorOf(const NodePtr& value, const Node& variable) const
{
    const int variableVector = m_computedValues.at(&variable);

    for (const Node* node : topologicalOrder({ value }, true))
    {
        if (node->operation == Operation::Variable)
        {
            if (shareTheirVector(*node, variable))
            {
                return true;
            }
            continue;
        }

        const auto computed = m_computedValues.find(node);
        if (computed != m_computedValues.end() && node->isField() && isStoredIn(computed->second, variableVector))
        {
            return true;
        }
    }
    return false;
}

/// After an assignment: the values depending on the variable, or stored in its vector, must be
/// computed again, and the components prepared with them must be prepared again.
void Compiler::forgetTheValuesDependingOn(const Node& variable)
{
    // the variables whose vector changed: this one, and the ones bound to the same vector of the scene
    sofa::type::vector<const Node*> changedVariables;
    sofa::type::vector<int> changedVectors;
    for (const auto& [node, vector] : m_computedValues)
    {
        if (node->operation == Operation::Variable && shareTheirVector(*node, variable))
        {
            changedVariables.push_back(node);
            changedVectors.push_back(vector);
        }
    }

    std::unordered_map<const Node*, bool> alreadyKnown;

    std::erase_if(m_computedValues, [&](const auto& computed)
    {
        const Node& node = *computed.first;
        if (node.operation == Operation::Variable)
        {
            return false;
        }

        bool isStoredInAChangedVector = false;
        for (const int changedVector : changedVectors)
        {
            isStoredInAChangedVector = isStoredInAChangedVector || (node.isField() && isStoredIn(computed.second, changedVector));
        }

        return isStoredInAChangedVector || dependsOnOneOf(node, changedVariables, alreadyKnown);
    });

    for (auto* preparations : { &m_componentPreparedFor, &m_geometricStiffnessPreparedFor })
    {
        for (auto& [component, preparedFor] : *preparations)
        {
            if (preparedFor && dependsOnOneOf(*preparedFor, changedVariables, alreadyKnown))
            {
                preparedFor = nullptr;
            }
        }
    }

    for (const auto& kept : m_plan.keptValues)
    {
        if (dependsOnOneOf(*kept.node, changedVariables, alreadyKnown))
        {
            throw std::logic_error("expression: '" + variable.name + "' is assigned after the linearization of an "
                                   "operator depending on it: linearize after the assignment");
        }
    }
}

/// Counts the uses of the value of each node: by the statements, and by the other nodes.
void Compiler::countUses()
{
    sofa::type::vector<NodePtr> roots;
    for (const auto& statement : m_plan.statements)
    {
        if (statement.kind != Statement::Kind::Linearize)
        {
            ++m_numberOfUses[statement.value.get()];
        }
        roots.push_back(statement.value);
    }

    for (const Node* node : topologicalOrder(roots, true))
    {
        if (isImported(*node))
        {
            continue;
        }

        for (const auto& input : node->inputs)
        {
            ++m_numberOfUses[input.get()];
        }
    }

    // The users which add their inputs into their own vector: a sum, a scale, a projection, and a
    // retraction for its scaled tangent (x + a t is one operation)
    for (const Node* user : topologicalOrder(roots, true))
    {
        for (std::size_t position = 0; position < user->inputs.size(); ++position)
        {
            const Node& input = *user->inputs[position];

            const bool addsItsInput = user->operation == Operation::Sum
                                      || user->operation == Operation::Scale
                                      || user->operation == Operation::Project
                                      || (user->operation == Operation::Retract && position == 1 && input.operation == Operation::Scale);
            const bool isAddedIntoAVectorOfItsUser = input.isField() ? isAddedIntoAVector(input)
                                                                     : input.operation == Operation::Sum || input.operation == Operation::Scale;

            if (addsItsInput && isAddedIntoAVectorOfItsUser && m_numberOfUses[&input] == 1 && !isImported(*user))
            {
                m_addedIntoTheirUser.insert(&input);
            }
        }
    }
}

/// The formula of the statement, for the printouts.
std::string Compiler::describe(const Statement& statement) const
{
    FormulaWriter writer({ statement.value }, FormulaWriter::Naming::Shared);

    switch (statement.kind)
    {
        case Statement::Kind::Assign:
            return writer.print(*statement.value, FormulaWriter::variableName(*statement.target), " <- ");

        case Statement::Kind::Evaluate:
            return writer.print(*statement.value, nameOf(*statement.value));

        case Statement::Kind::Linearize:
            return "linearize "
                   + writer.print(*statement.value, "(" + FormulaWriter::variableName(*statement.target) + ")", " -> ");
    }
    return {};
}

std::string Compiler::nameOf(const Node& node) const
{
    if (node.operation == Operation::Variable)
    {
        return FormulaWriter::variableName(node);
    }

    if (node.operation == Operation::Constant)
    {
        return FormulaWriter::number(node.factor);
    }

    if (const auto* name = m_names->nameOf(&node))
    {
        return *name;
    }

    return "tmp";
}

void Compiler::recordTheComponentStatesAtTheEnd()
{
    for (const auto& [component, preparedFor] : m_componentPreparedFor)
    {
        const auto variables = preparedFor ? variablesOf(*preparedFor) : sofa::type::vector<const Node*> {};
        m_plan.componentStatesAtEnd.push_back({ component, false, preparedFor, variables });
    }

    for (const auto& [mapping, cotangent] : m_geometricStiffnessPreparedFor)
    {
        const auto variables = cotangent ? variablesOf(*cotangent) : sofa::type::vector<const Node*> {};
        m_plan.componentStatesAtEnd.push_back({ mapping, true, cotangent, variables });
    }
}


/*****************************************************************************************
 * The reuse of the temporary vectors
 *****************************************************************************************/

/**
 * Gives each temporary vector, on each of its states, a slot: a vector of the Program. With
 * reuse, a slot is shared by the temporary vectors which are not alive at the same time (from
 * their first to their last use). Without reuse, each temporary vector has its own slots.
 */
void assignSlotsToTheTemporaryVectors(Plan& plan, bool reuse)
{
    // the first and the last task using each temporary vector
    std::map<int, std::pair<std::size_t, std::size_t>> lifetimes;
    for (std::size_t task = 0; task < plan.tasks.size(); ++task)
    {
        for (const int used : plan.tasks[task].vectorsUsed())
        {
            const Vector& vector = plan.vectors[used];
            const auto stored = vector.storage == Vector::Storage::Join ? vector.pieces : sofa::type::vector<int> { used };

            for (const int storedVector : stored)
            {
                if (plan.vectors[storedVector].storage != Vector::Storage::Temporary)
                {
                    continue;
                }

                const auto [lifetime, isNew] = lifetimes.insert({ storedVector, { task, task } });
                lifetime->second.second = task;
            }
        }
    }

    sofa::type::vector<std::pair<std::pair<std::size_t, std::size_t>, int>> byFirstUse;
    for (const auto& [vector, lifetime] : lifetimes)
    {
        byFirstUse.push_back({ lifetime, vector });
    }
    std::sort(byFirstUse.begin(), byFirstUse.end());

    // on each state, for each kind of vector (positions or derivatives): the last use of each slot
    std::map<std::pair<const void*, bool>, sofa::type::vector<std::size_t>> slotsInUseUntil;
    for (const auto& [lifetime, index] : byFirstUse)
    {
        Vector& vector = plan.vectors[index];
        for (std::size_t stateIndex = 0; stateIndex < vector.states.size(); ++stateIndex)
        {
            auto& slots = slotsInUseUntil[{ vector.states[stateIndex], vector.isPoint }];

            std::size_t slot = slots.size();
            if (reuse)
            {
                slot = 0;
                while (slot < slots.size() && slots[slot] >= lifetime.first)
                {
                    ++slot;
                }
            }

            if (slot == slots.size())
            {
                slots.push_back(0);
            }
            slots[slot] = lifetime.second;
            vector.slots[stateIndex] = static_cast<int>(slot);
        }
    }
}

}  // namespace


Plan compile(const Statements& statements, const CompileOptions& options)
{
    // 1. the translation of the statements into tasks
    Compiler compiler(statements, options);
    Plan plan = compiler.takePlan();

    // 2. the vectors of the Program used by the temporary vectors
    assignSlotsToTheTemporaryVectors(plan, options.reuseTemporaryVectors);

    // 3. the order between the tasks
    plan.dependencies = dependenciesOf(plan, options);

    return plan;
}

}  // namespace sofa::simulation::expression
