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
#include <sofa/component/integrationscheme/backward/IncrementalPotentialIntegrationScheme.h>

#include <sofa/core/ObjectFactory.h>
#include <sofa/helper/ScopedAdvancedTimer.h>
#include <sofa/helper/StringUtils.h>
#include <sofa/simulation/expression/Expressions.h>

#include <cmath>
#include <limits>

namespace sofa::component::integrationscheme::backward
{

namespace expr = sofa::simulation::expression;

struct IncrementalPotentialIntegrationScheme::Model
{
    expr::Context ctx;
    expr::Program program { ctx };
    sofa::type::vector<std::string> neglectedTerms;
    SReal h;
    core::MultiVecCoordId xResult;
    core::MultiVecDerivId vResult;

    expr::Field position, velocity;     // state of the scene at the beginning of the time step
    expr::Field x, v, f;                // state of the scene: point, unknown velocity, force
    expr::Field x0, v0, vStart, dv, b;  // owned by the program
    expr::Field xOfV, force, rhs;
    expr::Scalar phi;                   // the incremental potential, at x
    expr::Scalar slope;                 // -<b, dv>: derivative of phi along dv
    expr::LinOp A, M;
    std::unique_ptr<expr::LinearSystem> system;
    /// A + mu M, for increasing mu: used when A is not positive definite
    sofa::type::vector<std::pair<SReal, std::unique_ptr<expr::LinearSystem>>> regularized;
    core::behavior::LinearSolver* solver;
    sofa::type::vector<expr::Statements> trials; ///< v = vStart + alpha dv, alpha = 1, 1/2, 1/4...
    expr::Statements restart;                    ///< v = 0, i.e. x = x0: an admissible state
    std::string formulas; ///< human-readable potential, gradient and Hessian

    Model(const simulation::MappingGraph& graph, core::MultiVecCoordId xResult, core::MultiVecDerivId vResult,
          SReal h, SReal rM, SReal rK, unsigned nbTrials, core::behavior::LinearSolver* solver)
        : ctx(graph), h(h), xResult(xResult), vResult(vResult)
        , position(ctx.point("position")), velocity(ctx.tangent("velocity"))
        , x(ctx.point("x", xResult)), v(ctx.tangent("v", vResult)), f(ctx.cotangent("f"))
        , x0(ctx.newPoint("x0")), v0(ctx.newTangent("v0")), vStart(ctx.newTangent("v_start"))
        , dv(ctx.newTangent("dv")), b(ctx.newCotangent("b")), solver(solver)
    {
        const expr::DiffOptions neglect { expr::MissingRulePolicy::Neglect, &neglectedTerms };

        const auto E = ctx.potential(x);
        M = ctx.metric(x);
        const auto H = expr::grad(expr::grad(E, x), x, neglect);
        phi = 0.5 * expr::dot(M(v - v0), v - v0) + E
            + (0.5 * h * rM) * expr::dot(M(v), v) + (0.5 * h * rK) * expr::dot(H(v), v);

        // x is a function of the unknown, x(v) = x0 (+) h v, kept in the scene by the updates of v:
        // the gradient and the Hessian are evaluated at x
        xOfV = expr::retract(x0, h * v);
        const auto G = expr::grad(expr::substitute(phi, x, xOfV), v, neglect);
        A = expr::substitute(expr::grad(G, v, neglect), xOfV, x);

        force = -expr::grad(E, x);
        rhs = ctx.project(-expr::substitute(G, xOfV, x));
        slope = -1 * expr::dot(b, dv);
        system = std::make_unique<expr::LinearSystem>(program, A, solver);

        restart.assign({ expr::assign(v, 0 * v0), expr::assign(x, xOfV) });
        SReal alpha = 1;
        for (unsigned k = 0; k < nbTrials; ++k, alpha /= 2)
        {
            trials.push_back({ expr::assign(v, vStart + alpha * dv), expr::assign(x, xOfV), expr::evaluate(phi) });
        }
        formulas = expr::formula(phi, "Phi") + expr::formula(G, "grad Phi") + expr::formula(A, "hess Phi");
    }

    /// The system A + mu M (built at its first use).
    expr::LinearSystem& regularizedSystem(std::size_t k)
    {
        while (regularized.size() <= k)
        {
            const SReal mu = std::pow(10_sreal, static_cast<SReal>(regularized.size()) - 1); // 0.1, 1, 10...
            regularized.emplace_back(mu, std::make_unique<expr::LinearSystem>(program, A + mu * M, solver));
        }
        return *regularized[k].second;
    }

    bool isUpToDate(core::MultiVecCoordId xr, core::MultiVecDerivId vr, SReal dt, std::size_t nbTrials) const
    {
        return ctx.isUpToDate() && dt == h && nbTrials == trials.size()
            && xr.getDefaultId() == xResult.getDefaultId() && vr.getDefaultId() == vResult.getDefaultId();
    }
};

IncrementalPotentialIntegrationScheme::IncrementalPotentialIntegrationScheme()
    : d_maxNbIterationsNewton(initData(&d_maxNbIterationsNewton, 5u, "maxNbIterationsNewton", "Maximum number of Newton iterations per time step"))
    , d_residualThreshold(initData(&d_residualThreshold, 1e-12_sreal, "residualThreshold", "Newton stops when the squared norm of the projected gradient of the incremental potential is below this threshold"))
    , d_maxNbIterationsLineSearch(initData(&d_maxNbIterationsLineSearch, 10u, "maxNbIterationsLineSearch", "Maximum number of halvings of the step in the line search"))
    , d_sufficientDecrease(initData(&d_sufficientDecrease, 1e-4_sreal, "sufficientDecrease", "Armijo constant: a step is accepted if the incremental potential decreases by at least this fraction of its linear prediction"))
{}

IncrementalPotentialIntegrationScheme::~IncrementalPotentialIntegrationScheme() = default;

void IncrementalPotentialIntegrationScheme::doSetupIntegrationStep(const core::ExecParams*, SReal dt,
    sofa::core::MultiVecCoordId xResult, sofa::core::MultiVecDerivId vResult)
{
    // The expressions, their plans and their vectors are kept while the scene does not change
    const unsigned nbTrials = d_maxNbIterationsLineSearch.getValue() + 1;
    if (!m_model || !m_model->isUpToDate(xResult, vResult, dt, nbTrials))
    {
        m_model.reset();
        m_model = std::make_unique<Model>(m_mappingGraph, xResult, vResult, dt,
            d_rayleighMass.getValue(), d_rayleighStiffness.getValue(), nbTrials, l_linearSolver.get());
        m_model->program.mechanicalParams().setImplicit(true).setDt(dt);

        msg_info() << "Incremental potential, gradient and Hessian:" << msgendl << m_model->formulas;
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

void IncrementalPotentialIntegrationScheme::integrate(const core::ExecParams* params, SReal dt,
    sofa::core::MultiVecCoordId xResult, sofa::core::MultiVecDerivId vResult)
{
    SCOPED_TIMER("IncrementalPotential::integrate");

    setupIntegrationStep(params, dt, xResult, vResult);
    for (unsigned it = 0; it < std::max(1u, d_maxNbIterationsNewton.getValue()); ++it)
    {
        computeRHS(it == 0);
        if (it == 0 && !std::isfinite(m_phi))
        {
            // the initial guess v = v0 leads to an invalid state (e.g. an inverted element)
            msg_info() << "The initial guess v = v0 is not admissible (Phi = " << m_phi << "): start from v = 0";
            m_model->program.run(m_model->restart);
            computeRHS(true);
        }
        const SReal residual = evaluateResidual();
        msg_info() << "Newton iteration " << it << ": Phi = " << m_phi << ", squared gradient = " << residual;
        if (residual <= d_residualThreshold.getValue()) break;

        computeLHS(it == 0);
        solveLinearEquation();
        const SReal slope = descentDirection();
        if (!(slope < 0)) break;
        const SReal alpha = lineSearch(slope);
        msg_info() << "  step " << alpha;
    }
    finalizeIntegrationStep();
}

void IncrementalPotentialIntegrationScheme::computeRHS(bool)
{
    // in one run: the forces are computed once, for f (exposed to the other components), for the
    // right-hand side, and for the linearization of the Hessian
    auto& m = *m_model;
    m.program.run({ expr::assign(m.f, m.force), expr::assign(m.b, m.rhs), expr::evaluate(m.phi), expr::linearize(m.A) });
    m_phi = m.program.value(m.phi);
}

SReal IncrementalPotentialIntegrationScheme::evaluateResidual()
{
    return m_model->program.squaredNorm(m_model->b);
}

void IncrementalPotentialIntegrationScheme::computeLHS(bool)
{
    SCOPED_TIMER("assemble");
    m_model->system->assemble();
}

void IncrementalPotentialIntegrationScheme::solveLinearEquation()
{
    SCOPED_TIMER("solve");
    m_model->system->solve(m_model->b, m_model->dv);
}

SReal IncrementalPotentialIntegrationScheme::descentDirection()
{
    auto& m = *m_model;
    SReal slope = m.program.evaluate(m.slope);
    if (slope < 0) return slope;

    // The Hessian is not positive definite (e.g. a soft material in compression): A + mu M, with
    // mu increasing, gives a direction going from the Newton one to a scaled gradient descent
    SCOPED_TIMER("regularization");
    constexpr std::size_t nbRegularizations = 9; // mu = 0.1 ... 1e7
    for (std::size_t k = 0; k < nbRegularizations && !(slope < 0); ++k)
    {
        auto& system = m.regularizedSystem(k);
        system.assemble();
        system.solve(m.b, m.dv);
        slope = m.program.evaluate(m.slope);
        msg_info() << "  Hessian not positive definite: regularized with " << m.regularized[k].first << " M, slope " << slope;
    }
    msg_warning_when(!(slope < 0)) << "No descent direction for the incremental potential: the iterations stop.";
    return slope;
}

SReal IncrementalPotentialIntegrationScheme::lineSearch(SReal slope)
{
    SCOPED_TIMER("lineSearch");
    auto& m = *m_model;

    m.program.assign(m.vStart, m.v);

    // Near convergence, the decrease of Phi is below the precision of its value: it cannot be
    // measured, and the full step is taken if it leads to an admissible state
    const SReal precision = 1e3 * std::numeric_limits<SReal>::epsilon() * std::max<SReal>(1, std::abs(m_phi));
    const bool measurable = -slope > precision;

    const SReal c = d_sufficientDecrease.getValue();
    SReal alpha = 1;
    for (std::size_t k = 0; k < m.trials.size(); ++k, alpha /= 2)
    {
        m.program.run(m.trials[k]);
        const SReal phi = m.program.value(m.phi);
        if (measurable ? phi <= m_phi + c * alpha * slope : std::isfinite(phi)) // false if phi is not a number
        {
            m_phi = phi;
            return alpha;
        }
    }
    msg_warning() << "Line search: no sufficient decrease of the incremental potential after "
                  << m.trials.size() << " trials: the smallest step is kept.";
    return alpha * 2;
}

void IncrementalPotentialIntegrationScheme::updateStatesFromLinearSolution(SReal alpha, bool)
{
    auto& m = *m_model;
    m.program.run({ expr::assign(m.v, m.v + alpha * m.dv), expr::assign(m.x, m.xOfV) });
}

void registerIncrementalPotentialIntegrationScheme(sofa::core::ObjectFactory* factory)
{
    factory->registerObjects(core::ObjectRegistrationData("Time integrator using the backward Euler scheme, as the "
                                                          "minimization of an incremental potential: Newton iterations "
                                                          "with a line search on the energy.")
        .add< IncrementalPotentialIntegrationScheme >());
}

} // namespace sofa::component::integrationscheme::backward
