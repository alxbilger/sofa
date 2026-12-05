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
 * @brief Backward Euler time integration, written with the expression library.
 *
 * The scheme only states its residual; the Newton operator is derived:
 *
 *   x(v) = x0 (+) h v
 *   R(v) = M (v - v0) / h + g(x(v), v) + r_M M v + r_K H v
 *   A    = dR/dv = (1/h + r_M) M + dg/dv + (h + r_K) H     (up to the neglected terms)
 *
 * where g = gradient(Psi, x) is the generalized gradient of the scalar functions of the scene
 * (g = -f) and H = dg/dx. Each Newton iteration solves A dv = -P R(v) with the linked linear
 * solver, whatever it is (assembled or matrix-free), then v += dv.
 * With a single iteration (the default), it is the linearly implicit Euler scheme.
 */
class SOFA_COMPONENT_INTEGRATIONSCHEME_BACKWARD_API NewtonBackwardEulerIntegrationScheme :
    public sofa::simulation::integrationscheme::ImplicitIntegrationScheme
{
public:
    SOFA_CLASS(NewtonBackwardEulerIntegrationScheme, sofa::simulation::integrationscheme::ImplicitIntegrationScheme);

    Data<unsigned int> d_maxNbIterationsNewton; ///< Maximum number of Newton iterations per time step
    Data<SReal> d_residualThreshold; ///< Newton stops when the squared norm of the residual is below this threshold

    void integrate(const core::ExecParams* params, SReal dt, sofa::core::MultiVecCoordId xResult, sofa::core::MultiVecDerivId vResult) override;

    void computeLHS(bool firstIteration = false) override;
    void computeRHS(bool firstIteration = false) override;
    SReal evaluateResidual() override;
    void solveLinearEquation() override;
    void updateStatesFromLinearSolution(SReal alpha, bool firstIteration = false) override;

    SReal getVelocityIntegrationFactor() const override { return 1; }
    SReal getPositionIntegrationFactor() const override { return m_dt; }

protected:
    NewtonBackwardEulerIntegrationScheme();
    ~NewtonBackwardEulerIntegrationScheme() override;

    void doSetupIntegrationStep(const core::ExecParams* params, SReal dt, sofa::core::MultiVecCoordId xResult, sofa::core::MultiVecDerivId vResult) override;
    sofa::Size getIntegrationSchemeTimeOrder() const override { return 1; }

    struct Model; ///< expressions of the scheme
    std::unique_ptr<Model> m_model;
};

} // namespace sofa::component::integrationscheme::backward
