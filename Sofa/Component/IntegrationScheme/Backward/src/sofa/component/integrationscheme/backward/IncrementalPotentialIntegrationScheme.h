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
#include <sofa/component/integrationscheme/backward/config.h>
#include <sofa/simulation/integrationscheme/ImplicitIntegrationScheme.h>

#include <memory>

namespace sofa::component::integrationscheme::backward
{

/**
 * @brief Backward Euler time integration, as the minimization of an incremental potential.
 *
 * The velocity at the end of the time step minimizes
 *
 *   Phi(v) = 1/2 <M (v - v0), v - v0> + E(x0 (+) h v) + h (1/2 r_M <M v, v> + 1/2 r_K <H v, v>)
 *
 * where E is the potential energy of the scene (force fields and gravity), M the mass and H the
 * Hessian of E. Its gradient is h R(v), R being the residual of backward Euler (see
 * NewtonBackwardEulerIntegrationScheme), and its Hessian (1 + h r_M) M + (h^2 + h r_K) H is
 * symmetric. Both are derived from Phi by the expression library.
 *
 * Each Newton iteration solves Hessian * dv = -P gradient with the linked linear solver. If dv
 * does not decrease Phi (the Hessian is not positive definite, e.g. a soft material in
 * compression), the system is solved again with the Hessian + mu M, mu = 0.1, 1, 10... until it
 * does. Then the step is searched: v += alpha dv, with alpha = 1, 1/2, 1/4... until Phi decreases
 * enough (Armijo condition). A step leading to an invalid state (e.g. an inverted element, whose
 * energy is not a number) is rejected the same way; if the initial guess v = v0 is such a state,
 * the iterations start from v = 0 (x = x0) instead. This makes large time steps robust, provided
 * that all the force fields compute their potential energy.
 */
class SOFA_COMPONENT_INTEGRATIONSCHEME_BACKWARD_API IncrementalPotentialIntegrationScheme :
    public sofa::simulation::integrationscheme::ImplicitIntegrationScheme
{
public:
    SOFA_CLASS(IncrementalPotentialIntegrationScheme, sofa::simulation::integrationscheme::ImplicitIntegrationScheme);

    Data<unsigned int> d_maxNbIterationsNewton; ///< Maximum number of Newton iterations per time step
    Data<SReal> d_residualThreshold; ///< Newton stops when the squared norm of the projected gradient is below this threshold
    Data<unsigned int> d_maxNbIterationsLineSearch; ///< Maximum number of halvings of the step in the line search
    Data<SReal> d_sufficientDecrease; ///< Armijo constant: the step is accepted if Phi decreases by at least this fraction of the linear prediction

    /// Newton iterations with a line search, until the projected gradient of Phi vanishes
    void integrate(const core::ExecParams* params, SReal dt, sofa::core::MultiVecCoordId xResult, sofa::core::MultiVecDerivId vResult) override;

    /// Assembles the Hessian of Phi, if the linear solver needs a matrix
    void computeLHS(bool firstIteration = false) override;
    /// Computes the forces, b = -P grad Phi, Phi, and linearizes the Hessian, in one run
    void computeRHS(bool firstIteration = false) override;
    /// Squared norm of b
    SReal evaluateResidual() override;
    /// Solves Hessian * dv = b
    void solveLinearEquation() override;
    /// v += alpha dv, and x = x0 (+) h v (integrate uses the line search instead)
    void updateStatesFromLinearSolution(SReal alpha, bool firstIteration = false) override;

    SReal getVelocityIntegrationFactor() const override { return 1; }
    SReal getPositionIntegrationFactor() const override { return m_dt; }

protected:
    IncrementalPotentialIntegrationScheme();
    ~IncrementalPotentialIntegrationScheme() override;

    void doSetupIntegrationStep(const core::ExecParams* params, SReal dt, sofa::core::MultiVecCoordId xResult, sofa::core::MultiVecDerivId vResult) override;
    sofa::Size getIntegrationSchemeTimeOrder() const override { return 1; }

    /// Makes dv a descent direction for Phi: the Newton direction, or the solution of a regularized
    /// system if the Hessian is not positive definite. Returns the slope <grad Phi, dv>, negative
    /// unless no descent direction was found.
    SReal descentDirection();

    /// Moves along dv until Phi decreases enough. Returns the step taken.
    SReal lineSearch(SReal slope);

    struct Model; ///< expressions of the scheme
    std::unique_ptr<Model> m_model;
    SReal m_phi { 0 }; ///< Phi at the current velocity
};

} // namespace sofa::component::integrationscheme::backward
