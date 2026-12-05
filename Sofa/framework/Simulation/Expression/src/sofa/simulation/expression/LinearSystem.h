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

#include <sofa/simulation/expression/Program.h>

#include <map>

namespace sofa::core::behavior
{
class LinearSolver;
}

namespace sofa::simulation::expression
{

/**
 * @brief Linear system A u = b, with A a LinearOperator, solved by a SOFA LinearSolver.
 *
 * The caller does not know how the solver works (assembled matrix, matrix-free iterations,
 * direct or iterative): the operator is lowered to the interface every LinearSolver already
 * understands, i.e. the factors of the products of the components:
 *
 *   A = m M + b B + k K     (M: masses, B: damping, K: stiffness incl. geometric stiffness)
 *
 * The lowering recognizes this structure in the expression of A: every term must be a metric
 * product or a derivative of a gradient (or of a pullback), composed with pushforwards on the
 * input side and pullbacks on the output side, with one coefficient per kind of term shared
 * by all the components. Otherwise the construction throws, with the term that does not fit.
 * (TODO: an operator that does not fit could still be solved through a LinearSolver accepting
 * a matrix-free operator, applied with Program::apply.)
 *
 * The projective constraints are applied by the linear system itself (an outer Project in A
 * is accepted). The point and rate at which A is linearized must be variables of the scene,
 * since the components assemble at their current state.
 */
class SOFA_SIMULATION_EXPRESSION_API LinearSystem
{
public:
    LinearSystem(Program& program, LinearOperator linearOperator, core::behavior::LinearSolver* solver);

    /// Builds the system of the solver. The operator is linearized first, unless a run of the
    /// program already did it (see Program::linearize).
    void assemble();

    /// solution <- A^-1 rhs. Both are variables: assign the right-hand side to a variable first.
    void solve(const Field& rhs, const Field& solution);

    struct Factors
    {
        SReal m { 0 }; ///< factor of the metric (mass) products
        SReal b { 0 }; ///< factor of the derivatives of the forces with respect to the rate
        SReal k { 0 }; ///< factor of the derivatives of the forces with respect to the point
    };
    [[nodiscard]] const Factors& factors() const { return m_factors; }

private:
    void match(const NodePtr& node, SReal coefficient);
    SReal inputCoefficient(const NodePtr& t) const;
    static const Node* rootOf(const Node* n);

    Program& m_program;
    LinearOperator m_operator;
    core::behavior::LinearSolver* m_solver { nullptr };

    Factors m_factors;
    /// coefficient of each kind of product ('M', 'B', 'K'), per component
    std::map<std::pair<char, const void*>, SReal> m_contributions;

    const Node* m_point { nullptr };   ///< root point of the linearization
    const Node* m_rate { nullptr };    ///< root rate of the linearization
    sofa::type::vector<const Node*> m_mappingCotangents; ///< cotangents read by geometric stiffness
};

}  // namespace sofa::simulation::expression
