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

namespace expression = sofa::simulation::expression;

/**
 * Everything the scheme computes, written once as expressions of the expression library.
 *
 * The expressions are symbolic: building them does not compute anything. The program compiles
 * each list of statements into a plan (the calls of the components and the vector operations) the
 * first time it runs it, and keeps the plan and its vectors for the next runs. The model is
 * rebuilt only if the scene or the parameters change (see isUpToDate), so that nothing is
 * allocated from one time step to the next.
 */
struct IncrementalPotentialIntegrationScheme::Model
{
    expression::Context context;     ///< the mechanical states, forces, masses and mappings of the scene
    expression::Program program { context }; ///< compiles and runs the statements
    sofa::type::vector<std::string> neglectedTerms; ///< derivatives without a rule, ignored (e.g. dM/dx)
    SReal h;               ///< time step
    core::MultiVecCoordId xResult; ///< where the scene expects the position at the end of the step
    core::MultiVecDerivId vResult; ///< where the scene expects the velocity at the end of the step

    // Vectors of the scene
    expression::Field position, velocity;     ///< state at the beginning of the time step
    expression::Field x, v;                   ///< state during the iterations: x = x0 (+) h v, v the unknown
    expression::Field f;                      ///< force, exposed to the other components

    // Vectors owned by the program, allocated once
    expression::Field x0, v0;                 ///< copies of the state at the beginning of the time step
    expression::Field vStart;                 ///< v at the beginning of a line search
    expression::Field dv;                     ///< Newton direction, solution of A dv = b
    expression::Field b;                      ///< right-hand side: -P grad Phi

    // Expressions
    expression::Field xOfV;                   ///< x0 (+) h v: the position as a function of the unknown
    expression::Field force;                  ///< -grad E
    expression::Field rhs;                    ///< -P grad Phi, P being the projective constraints
    expression::Scalar phi;                   ///< the incremental potential, at x
    expression::Scalar slope;                 ///< -<b, dv> = <grad Phi, dv>: derivative of Phi along dv
    expression::LinearOperator A;             ///< Hessian of Phi, at x
    expression::LinearOperator M;             ///< mass, at x

    // Linear systems: the linear solver of the scene, applied to an operator
    core::behavior::LinearSolver* solver;
    std::unique_ptr<expression::LinearSystem> system; ///< A dv = b
    /// (mu, A + mu M) for increasing mu: used when A is not positive definite
    sofa::type::vector<std::pair<SReal, std::unique_ptr<expression::LinearSystem>>> regularized;

    // Statements run in the line search
    sofa::type::vector<expression::Statements> trials; ///< trials[k]: v = vStart + alpha dv, alpha = 2^-k, then Phi
    expression::Statements restart;                    ///< v = 0, i.e. x = x0: an admissible state

    std::string formulas; ///< human-readable potential, gradient and Hessian, printed with printLog

    Model(const simulation::MappingGraph& graph, core::MultiVecCoordId xResult, core::MultiVecDerivId vResult,
          SReal h, SReal rM, SReal rK, unsigned nbTrials, core::behavior::LinearSolver* solver)
        : context(graph), h(h), xResult(xResult), vResult(vResult)
        , position(context.point("position")), velocity(context.tangent("velocity"))
        , x(context.point("x", xResult)), v(context.tangent("v", vResult)), f(context.cotangent("f"))
        , x0(context.newPoint("x0")), v0(context.newTangent("v0")), vStart(context.newTangent("v_start"))
        , dv(context.newTangent("dv")), b(context.newCotangent("b")), solver(solver)
    {
        // Derivatives that have no rule (the derivative of the mass with respect to the position,
        // third derivatives of the energy in the Rayleigh term...) are neglected, and listed
        const expression::DifferentiationOptions neglect { expression::MissingRulePolicy::Neglect, &neglectedTerms };

        // The physics: the potential energy E of all the force fields and masses (gravity), the mass
        // M, and the Hessian H of E (the stiffness, up to the sign), only used by Rayleigh damping
        const auto E = context.potential(x);
        M = context.metric(x);
        const auto H = expression::gradient(expression::gradient(E, x), x, neglect);

        // The incremental potential. Its minimum is the velocity of backward Euler:
        // - kinetic term: 1/2 |v - v0|^2 in the norm of M (inertia);
        // - potential energy at the end of the step;
        // - Rayleigh damping, as a dissipation potential: h/2 (r_M <M v, v> + r_K <H v, v>).
        // dot(c, t) pairs a cotangent (M v, H v) with a tangent (v): the result is an energy.
        phi = 0.5 * expression::dot(M(v - v0), v - v0) + E
            + (0.5 * h * rM) * expression::dot(M(v), v) + (0.5 * h * rK) * expression::dot(H(v), v);

        // Phi is a function of v only through x(v) = x0 (+) h v. To differentiate with respect to v,
        // x is replaced by x(v): the chain rule then brings the factor h on grad E, and h^2 on its
        // Hessian. After differentiation, x(v) is replaced back by x: the scene keeps x equal to
        // x(v) (each update of v is followed by x = xOfV), so the gradient and the Hessian are
        // evaluated with the forces and the stiffness already computed at x.
        xOfV = expression::retract(x0, h * v);
        const auto G = expression::gradient(expression::substitute(phi, x, xOfV), v, neglect); // grad Phi = h R(v)
        A = expression::substitute(expression::gradient(G, v, neglect), xOfV, x);              // hess Phi, symmetric

        force = -expression::gradient(E, x);
        // Newton: A dv = -grad Phi. The projection P removes the constrained (fixed) dofs.
        rhs = context.project(-expression::substitute(G, xOfV, x));
        // dv is a combination of projected vectors, so <grad Phi, dv> = <P grad Phi, dv> = -<b, dv>
        slope = -1 * expression::dot(b, dv);
        system = std::make_unique<expression::LinearSystem>(program, A, solver);

        restart.assign({ expression::assign(v, 0 * v0), expression::assign(x, xOfV) });

        // One list of statements per step length of the line search: each is compiled once, and
        // reused at each iteration of each time step. A trial ends with the evaluation of Phi.
        SReal alpha = 1;
        for (unsigned k = 0; k < nbTrials; ++k, alpha /= 2)
        {
            trials.push_back({ expression::assign(v, vStart + alpha * dv), expression::assign(x, xOfV), expression::evaluate(phi) });
        }
        formulas = expression::formula(phi, "Phi") + expression::formula(G, "grad Phi") + expression::formula(A, "hess Phi");
    }

    /// The system A + mu M, mu = 10^(k-1). It is built at its first use, since most scenes never
    /// need it, and kept afterwards (its plans and, for a direct solver, its matrix pattern).
    /// M is used, rather than the identity, because it has the units of A (up to h^2 factors already
    /// in A) and does not depend on the resolution of the mesh.
    expression::LinearSystem& regularizedSystem(std::size_t k)
    {
        while (regularized.size() <= k)
        {
            const SReal mu = std::pow(10_sreal, static_cast<SReal>(regularized.size()) - 1); // 0.1, 1, 10...
            regularized.emplace_back(mu, std::make_unique<expression::LinearSystem>(program, A + mu * M, solver));
        }
        return *regularized[k].second;
    }

    /// The expressions depend on the scene (its states, forces, mappings), on the time step and on
    /// the vectors where the result is expected: if any of them changes, the model is rebuilt.
    bool isUpToDate(core::MultiVecCoordId xr, core::MultiVecDerivId vr, SReal dt, std::size_t nbTrials) const
    {
        return context.isUpToDate() && dt == h && nbTrials == trials.size()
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
    const unsigned nbTrials = d_maxNbIterationsLineSearch.getValue() + 1; // the full step, then the halvings
    if (!m_model || !m_model->isUpToDate(xResult, vResult, dt, nbTrials))
    {
        m_model.reset(); // release the vectors of the previous model before allocating the new ones
        m_model = std::make_unique<Model>(m_mappingGraph, xResult, vResult, dt,
            d_rayleighMass.getValue(), d_rayleighStiffness.getValue(), nbTrials, l_linearSolver.get());
        m_model->program.mechanicalParams().setImplicit(true).setDt(dt);

        msg_info() << "Incremental potential, gradient and Hessian:" << msgendl << m_model->formulas;
        msg_info_when(!m_model->neglectedTerms.empty()) << "Neglected terms:" << msgendl
            << sofa::helper::join(m_model->neglectedTerms.begin(), m_model->neglectedTerms.end(), msgendl);
    }

    // Start from the current state of the scene, with the initial guess v = v0 (constant velocity).
    // x0 and v0 are copied: x and v may be the same vectors as position and velocity.
    auto& m = *m_model;
    m.program.run({ expression::assign(m.x0, m.position),
                    expression::assign(m.v0, m.velocity),
                    expression::assign(m.v, m.v0),
                    expression::assign(m.x, m.xOfV) });
}

void IncrementalPotentialIntegrationScheme::integrate(const core::ExecParams* params, SReal dt,
    sofa::core::MultiVecCoordId xResult, sofa::core::MultiVecDerivId vResult)
{
    SCOPED_TIMER("IncrementalPotential::integrate");

    setupIntegrationStep(params, dt, xResult, vResult);

    // Newton iterations on grad Phi = 0, each one followed by a line search on Phi. At least one
    // iteration is done, so that the scheme always moves the scene.
    for (unsigned it = 0; it < std::max(1u, d_maxNbIterationsNewton.getValue()); ++it)
    {
        // forces, right-hand side b = -P grad Phi, Phi, and linearization of the Hessian
        computeRHS(it == 0);
        if (it == 0 && !std::isfinite(m_phi))
        {
            // The initial guess v = v0 leads to an invalid state (e.g. an inverted element): the
            // line search could not compare anything with it. x = x0 is valid, since the scene was
            // valid at the end of the previous time step.
            msg_info() << "The initial guess v = v0 is not admissible (Phi = " << m_phi << "): start from v = 0";
            m_model->program.run(m_model->restart);
            computeRHS(true);
        }

        // convergence: the projected gradient vanishes at the minimum
        const SReal residual = evaluateResidual();
        msg_info() << "Newton iteration " << it << ": Phi = " << m_phi << ", squared gradient = " << residual;
        if (residual <= d_residualThreshold.getValue()) break;

        computeLHS(it == 0);    // assembles A (if the linear solver needs a matrix)
        solveLinearEquation();  // A dv = b: the Newton direction

        // dv must decrease Phi; otherwise, a regularized direction. Without one, nothing can be done.
        const SReal slope = descentDirection();
        if (!(slope < 0)) break; // also stops if the slope is not a number

        // v = v + alpha dv, with alpha such that Phi decreases enough; x follows v
        const SReal alpha = lineSearch(slope);
        msg_info() << "  step " << alpha;
    }

    // nothing to copy: x and v are the vectors xResult and vResult
    finalizeIntegrationStep();
}

void IncrementalPotentialIntegrationScheme::computeRHS(bool)
{
    // In one run: the forces are computed once, for f (exposed to the other components), for the
    // right-hand side, and for the linearization of the Hessian (the components store what their
    // derivatives need). The value of Phi is the reference of the line search.
    auto& m = *m_model;
    m.program.run({ expression::assign(m.f, m.force), expression::assign(m.b, m.rhs), expression::evaluate(m.phi), expression::linearize(m.A) });
    m_phi = m.program.value(m.phi);
}

SReal IncrementalPotentialIntegrationScheme::evaluateResidual()
{
    // b = -P grad Phi = -h P R(v): the same criterion as NewtonBackwardEulerIntegrationScheme, up to h^2
    return m_model->program.squaredNorm(m_model->b);
}

void IncrementalPotentialIntegrationScheme::computeLHS(bool)
{
    SCOPED_TIMER("assemble");
    // builds the matrix of A for an assembled solver, does nothing for a matrix-free one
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

    // If A is positive definite, slope = -<b, A^-1 b> < 0: the Newton direction decreases Phi
    SReal slope = m.program.evaluate(m.slope);
    if (slope < 0) return slope;

    // The Hessian is not positive definite (e.g. a soft material in compression or buckling).
    // dv = (A + mu M)^-1 b, with mu increasing: for a large mu, dv ~ 1/mu M^-1 b, a gradient descent
    // in the metric of the mass, whose slope -1/mu <b, M^-1 b> is negative. In between, dv is close
    // to the Newton direction, which keeps the convergence fast. The smallest mu that works is kept.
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

    // the trials start from the current velocity
    m.program.assign(m.vStart, m.v);

    // Near convergence, the decrease of Phi is below the precision of its value: it cannot be
    // measured, and the full step is taken if it leads to an admissible state
    const SReal precision = 1e3 * std::numeric_limits<SReal>::epsilon() * std::max<SReal>(1, std::abs(m_phi));
    const bool measurable = -slope > precision;

    // Backtracking: alpha = 1, 1/2, 1/4... The first step length satisfying the Armijo condition
    //   Phi(v_start + alpha dv) <= Phi(v_start) + c alpha slope
    // is accepted: Phi decreases by at least the fraction c of the decrease predicted by the slope.
    // Close to the solution, Newton's full step satisfies it, and the convergence stays quadratic.
    const SReal c = d_sufficientDecrease.getValue();
    SReal alpha = 1;
    for (std::size_t k = 0; k < m.trials.size(); ++k, alpha /= 2)
    {
        m.program.run(m.trials[k]); // v = v_start + alpha dv, x = x0 (+) h v, Phi
        const SReal phi = m.program.value(m.phi);
        // A comparison with a NaN is false: a state where Phi is not a number (e.g. an inverted
        // element) is rejected like a state where Phi is too large
        if (measurable ? phi <= m_phi + c * alpha * slope : std::isfinite(phi))
        {
            m_phi = phi;
            return alpha;
        }
    }

    // The scene is left at the last trial, the smallest step
    msg_warning() << "Line search: no sufficient decrease of the incremental potential after "
                  << m.trials.size() << " trials: the smallest step is kept.";
    return alpha * 2; // alpha was halved once more after the last trial
}

void IncrementalPotentialIntegrationScheme::updateStatesFromLinearSolution(SReal alpha, bool)
{
    // Not used by integrate, which moves the state in lineSearch: part of the interface of
    // ImplicitIntegrationScheme, for the callers driving the iterations themselves
    auto& m = *m_model;
    m.program.run({ expression::assign(m.v, m.v + alpha * m.dv), expression::assign(m.x, m.xOfV) });
}

void registerIncrementalPotentialIntegrationScheme(sofa::core::ObjectFactory* factory)
{
    factory->registerObjects(core::ObjectRegistrationData("Time integrator using the backward Euler scheme, as the "
                                                          "minimization of an incremental potential: Newton iterations "
                                                          "with a line search on the energy.")
        .add< IncrementalPotentialIntegrationScheme >());
}

} // namespace sofa::component::integrationscheme::backward
