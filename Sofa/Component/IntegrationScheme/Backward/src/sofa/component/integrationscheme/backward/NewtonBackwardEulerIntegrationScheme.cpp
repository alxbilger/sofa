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
#include <sofa/component/integrationscheme/backward/NewtonBackwardEulerIntegrationScheme.h>

#include <sofa/core/ObjectFactory.h>
#include <sofa/helper/ScopedAdvancedTimer.h>
#include <sofa/helper/StringUtils.h>
#include <sofa/simulation/expression/Expressions.h>

namespace sofa::component::integrationscheme::backward
{

namespace expr = sofa::simulation::expression;

struct NewtonBackwardEulerIntegrationScheme::Model
{
    expr::Context ctx;
    expr::Program program { ctx };
    sofa::type::vector<std::string> neglectedTerms;
    SReal h;
    core::MultiVecCoordId xResult;
    core::MultiVecDerivId vResult;

    expr::Field position, velocity; // state of the scene at the beginning of the time step
    expr::Field x, v, f;            // state of the scene: point, unknown velocity, force
    expr::Field x0, v0, dv, b;      // owned by the program
    expr::Field xOfV, force, rhs;
    expr::LinearOperator A;
    std::unique_ptr<expr::LinearSystem> system;
    std::string formulas; ///< human-readable residual and operator

    Model(const simulation::MappingGraph& graph, core::MultiVecCoordId xResult, core::MultiVecDerivId vResult,
          SReal h, SReal rM, SReal rK, core::behavior::LinearSolver* solver)
        : ctx(graph), h(h), xResult(xResult), vResult(vResult)
        , position(ctx.point("position")), velocity(ctx.tangent("velocity"))
        , x(ctx.point("x", xResult)), v(ctx.tangent("v", vResult)), f(ctx.cotangent("f"))
        , x0(ctx.newPoint("x0")), v0(ctx.newTangent("v0")), dv(ctx.newTangent("dv")), b(ctx.newCotangent("b"))
    {
        const expr::DiffOptions neglect { expr::MissingRulePolicy::Neglect, &neglectedTerms };

        const auto g = expr::grad(ctx.potential(x, v), x);
        const auto M = ctx.metric(x);
        const auto R = (1 / h) * M(v - v0) + g + rM * M(v) + rK * expr::grad(g, x, neglect)(v);

        // x is a function of the unknown, x(v) = x0 (+) h v, kept in the scene by the updates of v:
        // the residual and its derivative are evaluated at x
        xOfV = expr::retract(x0, h * v);
        A = expr::substitute(expr::grad(expr::substitute(R, x, xOfV), v, neglect), xOfV, x);

        force = -g;
        rhs = ctx.project(-R);
        system = std::make_unique<expr::LinearSystem>(program, A, solver);
        formulas = expr::formula(R, "R") + expr::formula(A, "A");
    }

    bool isUpToDate(core::MultiVecCoordId xr, core::MultiVecDerivId vr, SReal dt) const
    {
        return ctx.isUpToDate() && dt == h && xr.getDefaultId() == xResult.getDefaultId()
            && vr.getDefaultId() == vResult.getDefaultId();
    }
};

NewtonBackwardEulerIntegrationScheme::NewtonBackwardEulerIntegrationScheme()
    : d_maxNbIterationsNewton(initData(&d_maxNbIterationsNewton, 1u, "maxNbIterationsNewton", "Maximum number of Newton iterations per time step (1: linearly implicit Euler)"))
    , d_residualThreshold(initData(&d_residualThreshold, 0_sreal, "residualThreshold", "Newton stops when the squared norm of the residual is below this threshold"))
{}

NewtonBackwardEulerIntegrationScheme::~NewtonBackwardEulerIntegrationScheme() = default;

void NewtonBackwardEulerIntegrationScheme::doSetupIntegrationStep(const core::ExecParams*, SReal dt,
    sofa::core::MultiVecCoordId xResult, sofa::core::MultiVecDerivId vResult)
{
    // The expressions, their plans and their vectors are kept while the scene does not change
    if (!m_model || !m_model->isUpToDate(xResult, vResult, dt))
    {
        m_model.reset();
        m_model = std::make_unique<Model>(m_mappingGraph, xResult, vResult, dt,
            d_rayleighMass.getValue(), d_rayleighStiffness.getValue(), l_linearSolver.get());
        m_model->program.mechanicalParams().setImplicit(true).setDt(dt);

        msg_info() << "Residual and Newton operator:" << msgendl << m_model->formulas;
        msg_info_when(!m_model->neglectedTerms.empty()) << "Neglected terms:" << msgendl
            << sofa::helper::join(m_model->neglectedTerms.begin(), m_model->neglectedTerms.end(), msgendl);
    }

    // start from the current state of the scene, with the initial guess v = v0
    auto& m = *m_model;
    m.program.run({ expr::assign(m.x0, m.position),
                    expr::assign(m.v0, m.velocity),
                    expr::assign(m.v, m.v0),
                    expr::assign(m.x, m.xOfV) });
}

void NewtonBackwardEulerIntegrationScheme::integrate(const core::ExecParams* params, SReal dt,
    sofa::core::MultiVecCoordId xResult, sofa::core::MultiVecDerivId vResult)
{
    SCOPED_TIMER("NewtonBackwardEuler::integrate");
    setupIntegrationStep(params, dt, xResult, vResult);

    for (unsigned it = 0; it < std::max(1u, d_maxNbIterationsNewton.getValue()); ++it)
    {
        computeRHS(it == 0);
        const SReal residual = evaluateResidual();
        msg_info() << "Newton iteration " << it << ": squared residual = " << residual;
        if (residual <= d_residualThreshold.getValue()) break;

        computeLHS(it == 0);
        solveLinearEquation();
        updateStatesFromLinearSolution(1, it == 0);
    }

    finalizeIntegrationStep();
}

void NewtonBackwardEulerIntegrationScheme::computeRHS(bool)
{
    // in one run, so that the forces are computed once: for f (exposed to the other
    // components), for the right-hand side, and for the linearization of A
    auto& m = *m_model;
    m.program.run({ expr::assign(m.f, m.force), expr::assign(m.b, m.rhs), expr::linearize(m.A) });
}

SReal NewtonBackwardEulerIntegrationScheme::evaluateResidual()
{
    return m_model->program.squaredNorm(m_model->b);
}

void NewtonBackwardEulerIntegrationScheme::computeLHS(bool)
{
    SCOPED_TIMER("assemble");
    m_model->system->assemble();
}

void NewtonBackwardEulerIntegrationScheme::solveLinearEquation()
{
    SCOPED_TIMER("solve");
    m_model->system->solve(m_model->b, m_model->dv);
}

void NewtonBackwardEulerIntegrationScheme::updateStatesFromLinearSolution(SReal alpha, bool)
{
    auto& m = *m_model;
    m.program.run({ expr::assign(m.v, m.v + alpha * m.dv), expr::assign(m.x, m.xOfV) });
}

void registerNewtonBackwardEulerIntegrationScheme(sofa::core::ObjectFactory* factory)
{
    factory->registerObjects(core::ObjectRegistrationData("Time integrator using the backward Euler scheme, "
                                                          "solved with Newton iterations whose operator is derived from the residual.")
        .add< NewtonBackwardEulerIntegrationScheme >());
}

} // namespace sofa::component::integrationscheme::backward
