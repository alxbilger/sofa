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
#include <sofa/defaulttype/VecTypes.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>

namespace sofa
{

/**
 * Same mass-spring system and same reference solution as EulerImplicitDynamic_test: for a linear
 * spring, one Newton iteration of the Newton backward Euler scheme is the linearly implicit
 * Euler scheme. The linear solver of the fixture is a CGLinearSolver (matrix-free): the scheme
 * does not know it.
 */
struct NewtonBackwardEulerDynamic_test : public component::integrationscheme::testing::IntegrationSchemeSpringTest
{
    using DataTypes = defaulttype::Vec3Types;

    type::vector<double> positionsArray;
    type::vector<double> velocitiesArray;

    void createScene(double K, double m, double l0, double rm, double rk)
    {
        this->prepareScene(K, m, l0);
        simpleapi::createObject(m_si.root, "NewtonBackwardEulerIntegrationScheme", {
            { "rayleighStiffness", simpleapi::str(rk)},
            { "rayleighMass", simpleapi::str(rm)}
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

TEST_F(NewtonBackwardEulerDynamic_test, high_dt_without_damping)
{
    this->createScene(100, 10, 1, 0, 0);
    this->generateDiscreteMassPositions(0.1, 100, 10, 1, 0, 10, 2, 0, 0);
    this->compareSimulatedToTheoreticalPositions(1e-10, 0.1);
}

TEST_F(NewtonBackwardEulerDynamic_test, high_dt_with_damping)
{
    this->createScene(100, 10, 1, 0.1, 0.1);
    this->generateDiscreteMassPositions(0.1, 100, 10, 1, 0, 10, 2, 0.1, 0.1);
    this->compareSimulatedToTheoreticalPositions(1e-10, 0.1);
}

TEST_F(NewtonBackwardEulerDynamic_test, small_dt_with_rayleigh_mass)
{
    this->createScene(10, 100, 1, 0.1, 0);
    this->generateDiscreteMassPositions(0.001, 10, 100, 1, 0, 10, 2, 0.1, 0);
    this->compareSimulatedToTheoreticalPositions(1e-10, 0.001);
}

} // namespace sofa
