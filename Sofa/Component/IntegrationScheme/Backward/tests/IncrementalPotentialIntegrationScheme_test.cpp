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
#include <sofa/testing/BaseSimulationTest.h>
#include <sofa/component/integrationscheme/testing/IntegrationSchemeSpringTest.h>
#include <sofa/component/statecontainer/MechanicalObject.h>
#include <sofa/core/MechanicalParams.h>
#include <sofa/core/behavior/ForceField.h>
#include <sofa/defaulttype/VecTypes.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>

#include <cmath>

namespace sofa
{

/**
 * Same mass-spring system and reference solution as NewtonBackwardEulerDynamic_test. The energy of
 * a linear spring is quadratic: the first Newton step minimizes the incremental potential, so the
 * scheme is the linearly implicit Euler scheme, with one iteration or more.
 */
struct IncrementalPotentialDynamic_test : public component::integrationscheme::testing::IntegrationSchemeSpringTest
{
    using DataTypes = defaulttype::Vec3Types;

    type::vector<double> positionsArray;
    type::vector<double> velocitiesArray;

    void createScene(double K, double m, double l0, double rm, double rk, unsigned nbIterations)
    {
        this->prepareScene(K, m, l0);
        simpleapi::createObject(m_si.root, "IncrementalPotentialIntegrationScheme", {
            { "rayleighStiffness", simpleapi::str(rk)},
            { "rayleighMass", simpleapi::str(rm)},
            { "maxNbIterationsNewton", simpleapi::str(nbIterations)}
        });
    }

    void generateDiscreteMassPositions(double h, double K, double m, double z0, double v0, double g, double finalTime, double rm, double rk)
    {
        const int size = int(finalTime / h);
        positionsArray.push_back(z0);
        velocitiesArray.push_back(v0);

        const double denominator = h * (h + rk) * K + (1 + h * rm) * m;
        const double constant = -(rk + h) * K - rm * m;
        for (int i = 1; i < size + 1; i++)
        {
            velocitiesArray.push_back(velocitiesArray[i - 1] + h * (-K * (positionsArray[i - 1] - z0) - m * g + velocitiesArray[i - 1] * constant) / denominator);
            positionsArray.push_back(positionsArray[i - 1] + h * velocitiesArray[i]);
        }
    }

    void compareSimulatedToTheoreticalPositions(double tolerance, double h)
    {
        m_si.initScene();
        const auto massNode = m_si.root->getChild("MassNode");
        auto dofs = massNode->get<component::statecontainer::MechanicalObject<DataTypes>>(m_si.root->SearchDown);
        ASSERT_NE(dofs, nullptr);

        int i = 0;
        double time = m_si.root->getTime();
        do
        {
            const auto p0 = dofs->read(core::vec_id::read_access::position)->getValue()[0];
            EXPECT_NEAR(p0[1], positionsArray[i], tolerance) << "at time " << time;

            m_si.simulate(h);
            time = m_si.root->getTime();
            i++;
        }
        while (time < 2);
    }
};

TEST_F(IncrementalPotentialDynamic_test, high_dt_without_damping)
{
    this->createScene(100, 10, 1, 0, 0, 1);
    this->generateDiscreteMassPositions(0.1, 100, 10, 1, 0, 10, 2, 0, 0);
    this->compareSimulatedToTheoreticalPositions(1e-10, 0.1);
}

TEST_F(IncrementalPotentialDynamic_test, high_dt_with_damping)
{
    this->createScene(100, 10, 1, 0.1, 0.1, 1);
    this->generateDiscreteMassPositions(0.1, 100, 10, 1, 0, 10, 2, 0.1, 0.1);
    this->compareSimulatedToTheoreticalPositions(1e-10, 0.1);
}

TEST_F(IncrementalPotentialDynamic_test, more_iterations_give_the_same_solution)
{
    this->createScene(100, 10, 1, 0.1, 0.1, 5);
    this->generateDiscreteMassPositions(0.1, 100, 10, 1, 0, 10, 2, 0.1, 0.1);
    this->compareSimulatedToTheoreticalPositions(1e-10, 0.1);
}

/// psi(x) = k (x - 1 - log x): minimal at x = 1, infinite at x = 0, not a number for x < 0 (like
/// the energy of an inverted Neo-Hookean element)
class LogBarrier : public core::behavior::ForceField<defaulttype::Vec1Types>
{
public:
    SOFA_CLASS(LogBarrier, SOFA_TEMPLATE(core::behavior::ForceField, defaulttype::Vec1Types));
    SReal k { 1 };

    void addForce(const core::MechanicalParams*, DataVecDeriv& f, const DataVecCoord& x, const DataVecDeriv&) override
    {
        auto F = helper::getWriteAccessor(f);
        const auto X = helper::getReadAccessor(x);
        for (std::size_t i = 0; i < X.size(); ++i) F[i][0] -= k * (1 - 1 / X[i][0]);
        m_x = X.ref();
    }
    SReal getPotentialEnergy(const core::MechanicalParams*, const DataVecCoord& x) const override
    {
        SReal e = 0;
        for (const auto& xi : helper::getReadAccessor(x)) e += k * (xi[0] - 1 - std::log(xi[0]));
        return e;
    }

protected:
    void doAddDForce(const core::MechanicalParams* mparams, const AddDForceVectors& vectors) override
    {
        auto DF = helper::getWriteAccessor(vectors.df);
        const auto DX = helper::getReadAccessor(vectors.dx);
        for (std::size_t i = 0; i < DX.size(); ++i)
            DF[i][0] -= mparams->kFactor() * k / (m_x[i][0] * m_x[i][0]) * DX[i][0];
    }
    VecCoord m_x; ///< linearization point
};

/**
 * One dof of mass m in the barrier, thrown towards x = 0 at the speed v0: the full Newton step,
 * and even the initial guess x0 + h v0, are beyond the barrier. The line search must reject them,
 * and converge to the backward Euler solution, which is admissible.
 */
struct IncrementalPotentialBarrier_test : public BaseSimulationTest
{
    static constexpr SReal m = 1, k = 1, h = 0.1, x0 = 1, v0 = -30;

    void doSetUp() override
    {
        this->loadPlugins({ Sofa.Component.IntegrationScheme, Sofa.Component.LinearSolver.Iterative,
                            Sofa.Component.StateContainer, Sofa.Component.Mass });
    }

    /// v such that m (v - v0) / h + k (1 - 1 / (x0 + h v)) = 0, with x0 + h v > 0 (bisection: the
    /// residual is increasing, from -infinity at the barrier)
    static SReal backwardEulerVelocity()
    {
        const auto residual = [](SReal v) { return m * (v - v0) / h + k * (1 - 1 / (x0 + h * v)); };
        SReal low = -x0 / h * (1 - 1e-15), high = 0;
        for (int i = 0; i < 200; ++i)
        {
            const SReal mid = 0.5 * (low + high);
            (residual(mid) < 0 ? low : high) = mid;
        }
        return 0.5 * (low + high);
    }
};

TEST_F(IncrementalPotentialBarrier_test, line_search_keeps_the_state_admissible)
{
    SceneInstance si;
    si.root->setGravity({ 0, 0, 0 });
    simpleapi::createObject(si.root, "DefaultAnimationLoop", {});
    simpleapi::createObject(si.root, "IncrementalPotentialIntegrationScheme", {
        { "maxNbIterationsNewton", "50" }, { "residualThreshold", "1e-24" } });
    simpleapi::createObject(si.root, "CGLinearSolver", {
        { "iterations", "10" }, { "tolerance", "1e-30" }, { "threshold", "1e-30" } });
    simpleapi::createObject(si.root, "MechanicalObject", {
        { "template", "Vec1" }, { "position", simpleapi::str(x0) }, { "velocity", simpleapi::str(v0) } });
    simpleapi::createObject(si.root, "UniformMass", { { "template", "Vec1" }, { "totalMass", simpleapi::str(m) } });
    auto barrier = core::objectmodel::New<LogBarrier>();
    barrier->k = k;
    si.root->addObject(barrier);

    si.initScene();
    auto dofs = si.root->get<component::statecontainer::MechanicalObject<defaulttype::Vec1Types>>();
    ASSERT_NE(dofs, nullptr);
    ASSERT_LT(x0 + h * v0, 0); // the predictor is beyond the barrier

    si.simulate(h);

    const SReal v = backwardEulerVelocity();
    const SReal x = dofs->read(core::vec_id::read_access::position)->getValue()[0][0];
    EXPECT_GT(x, 0);
    EXPECT_NEAR(x, x0 + h * v, 1e-10);
    EXPECT_NEAR(dofs->read(core::vec_id::read_access::velocity)->getValue()[0][0], v, 1e-9);
}

} // namespace sofa
