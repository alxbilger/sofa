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
#pragma once

#include <sofa/simulation/expression/Expression.h>

/**
 * @file Plan.h
 * @brief What a Program runs: statements, compiled into a Plan, a flat list of instructions.
 */
namespace sofa::simulation::expression
{

/// One thing to compute.
struct SOFA_SIMULATION_CORE_API Statement
{
    enum class Kind
    {
        Assign,    ///< target <- value
        Evaluate,  ///< compute the scalar value
        Linearize  ///< prepare the application of the operator (target: seed, value: output)
    };
    Kind kind;
    NodePtr target;
    NodePtr value;
};
using Statements = sofa::type::vector<Statement>;

/// variable <- value. The variable must have been created by the Context.
SOFA_SIMULATION_CORE_API Statement assign(const Field& variable, const Field& value);

/// Computes s. Read its value with Program::value.
SOFA_SIMULATION_CORE_API Statement evaluate(const Scalar& s);

/**
 * @brief Prepares the application of an operator: calls the components at the point where the
 * operator is linearized (e.g. addForce before addDForce), and keeps the vectors that its
 * application reads. Program::apply and LinearSystem then reuse this linearization.
 */
SOFA_SIMULATION_CORE_API Statement linearize(const LinOp& op);

/// A component whose hidden state is prepared by one call and used by others (see Node::linearization).
struct SOFA_SIMULATION_CORE_API Linearization
{
    const void* component { nullptr };
    char what { 0 };            ///< 'J': mapping applied at a point ; 'K': mapping prepared for a
                                ///< cotangent (updateK) ; 'G': force field called at a point (addForce)
    const Node* node { nullptr }; ///< the Map, the cotangent or the Gradient
    auto operator<=>(const Linearization&) const = default;
};

/**
 * @brief One atomic operation: a call of a component method, or an operation on vectors.
 *
 * Operands are indices of vectors in the Plan (or of scalars for the scalar instructions).
 * -1 means no operand.
 */
struct SOFA_SIMULATION_CORE_API Instruction
{
    enum class Kind
    {
        Clear,       ///< out = 0
        VOp,         ///< out = a + factor * b   (a, b optional; -1: zero)
        Project,     ///< out = P out           projectResponse of the constraints on the states of out
        Written,     ///< out (a variable) has a new value (bookkeeping, nothing computed)
        Propagate,   ///< out (a variable of the scene) has a new value: pushed to the mapped states
        Apply,       ///< out = phi(a)                                  BaseMapping::apply
        ApplyJ,      ///< out = J a                                     BaseMapping::applyJ
        ApplyJT,     ///< out += J^T a                                  BaseMapping::applyJT
        UpdateK,     ///< prepares dJ^T[a] (a: cotangent of the child)  BaseMapping::updateK
        ApplyDJT,    ///< out += factor dJ^T[a] b                       BaseMapping::applyDJT
        AddForce,    ///< out += -grad psi(a; b)                        BaseForceField::addForce
        AddDForce,   ///< out += (factor K + factor2 B)(a; b) c         BaseForceField::addDForce
        AddMDx,      ///< out += factor M b                             BaseMass::addMDx
        Energy,      ///< scalar out = psi(a)                           BaseForceField::getPotentialEnergy
        SquaredNorm, ///< scalar out = |a|^2
        Dot,         ///< scalar out = <a, b>
        SetScalar,   ///< scalar out = factor
        AddScalar    ///< scalar out += factor * scalar a
    };
    Kind kind;
    const Node* node { nullptr };   ///< the node it computes (gives the component)
    int out { -1 }, a { -1 }, b { -1 }, c { -1 };
    SReal factor { 1 }, factor2 { 0 };

    Linearization prepares;                       ///< the linearization this call prepares, if any
    sofa::type::vector<Linearization> needs;      ///< the linearizations this call uses

    [[nodiscard]] bool isComponentCall() const;

    /// Does it compute something? (Written is bookkeeping, done by the Program in the order of the plan.)
    [[nodiscard]] bool isTask() const { return kind != Kind::Written; }

    /// The operands which are vectors (the others are scalars).
    [[nodiscard]] sofa::type::vector<int> vectors() const;
};

/// A vector of a plan: one vector of each of its states.
struct SOFA_SIMULATION_CORE_API Vector
{
    enum class Kind
    {
        Temporary, ///< allocated by the Program, reused by other plans when it is dead
        Kept,      ///< allocated by the Program for this plan only: its value is read later (linearization)
        Variable,  ///< the vector of a variable (bound to the scene, or owned by the Program)
        Imported,  ///< a vector kept by the linearization of an operator
        Join       ///< made of the vectors of other vectors (one per state), no storage
    };
    Kind kind { Kind::Temporary };
    bool point { false };          ///< VecCoordId or VecDerivId
    StateList states;
    std::string name, definition;  ///< for printing
    const Node* node { nullptr };  ///< the node it holds (Variable: the variable)
    sofa::type::vector<int> pieces; ///< Join: the vectors, one per state
    sofa::type::vector<int> slots;  ///< Temporary: per state, index in the pool of the Program
};

/**
 * @brief Compiled statements: the instructions, and the vectors they use.
 *
 * Built by compile() (Compiler.h), run by a Program. Printing it lists the operations
 * actually executed.
 */
struct SOFA_SIMULATION_CORE_API Plan
{
    Statements statements;
    sofa::type::vector<std::string> descriptions; ///< of the statements, for printing
    sofa::type::vector<Instruction> instructions;
    sofa::type::vector<Vector> vectors;
    std::size_t nbScalars { 0 };
    sofa::type::vector<std::string> scalarNames;

    /// Scalars computed by Evaluate statements, and their index
    sofa::type::vector<std::pair<const Node*, int>> results;

    /// Linearize statements: values kept for the application of the operators, and their vector
    sofa::type::vector<std::pair<const Node*, int>> exports;

    /// Linearizations used but not prepared by the plan (prepared by a Linearize statement before)
    sofa::type::vector<Linearization> requirements;

    /**
     * For each instruction, the instructions which must be finished before it starts (indices in
     * instructions, only the direct ones). Instructions which do not depend on each other could
     * run in parallel. See dependenciesOf() in Compiler.h for the rules.
     */
    sofa::type::vector<sofa::type::vector<int>> dependencies;

    /// The instructions, numbered as in the plan.
    [[nodiscard]] std::string toString() const;

    /// The instructions as tasks: each one with the tasks it waits for, then the stages (the tasks
    /// of a stage only wait for tasks of the previous stages).
    [[nodiscard]] std::string tasksToString() const;

    /// The graph of the tasks, in the Graphviz format (e.g. dot -Tsvg plan.dot -o plan.svg).
    [[nodiscard]] std::string toDot() const;
};

}  // namespace sofa::simulation::expression
