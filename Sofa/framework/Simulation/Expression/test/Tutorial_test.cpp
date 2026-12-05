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

#include <sofa/component/statecontainer/MechanicalObject.h>
#include <sofa/core/behavior/LinearSolver.h>
#include <sofa/defaulttype/VecTypes.h>
#include <sofa/simpleapi/SimpleApi.h>
#include <sofa/simulation/MappingGraph.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/expression/Expressions.h>

/**
 * The code of the tutorial of README.md (section 4), one test per lesson. If a test fails, the
 * tutorial is wrong: fix both.
 *
 * The scene: two particles joined by a spring, the first one fixed.
 *
 *   particle 0: fixed at the origin
 *   particle 1: at (1.5, 0, 0), velocity (-1, 0, 0), mass 1
 *   spring: stiffness 100, rest length 1   -> elongation 0.5, energy 12.5, force 50
 */
namespace sofa
{

namespace
{

namespace expression = simulation::expression;
using MechanicalObject3D = component::statecontainer::MechanicalObject<defaulttype::Vec3Types>;

class Tutorial : public testing::BaseSimulationTest
{
protected:
    static constexpr SReal stiffness = 100;
    static constexpr SReal mass = 1;    // of each particle
    static constexpr SReal h = 0.1;     // time step

    simulation::Node::SPtr root;
    MechanicalObject3D* particles { nullptr };
    core::behavior::LinearSolver* linearSolver { nullptr };
    simulation::MappingGraph mappingGraph;

    void doSetUp() override
    {
        loadPlugins({ "Sofa.Component.StateContainer", "Sofa.Component.Mass", "Sofa.Component.SolidMechanics.Spring",
                      "Sofa.Component.Constraint.Projective", "Sofa.Component.LinearSolver.Iterative" });

        root = simpleapi::createRootNode(simpleapi::createSimulation(), "root");
        root->setGravity({ 0, 0, 0 });

        simpleapi::createObject(root, "DefaultAnimationLoop", {});
        simpleapi::createObject(root, "CGLinearSolver", { { "iterations", "100" }, { "tolerance", "1e-20" }, { "threshold", "1e-20" } });
        simpleapi::createObject(root, "MechanicalObject", { { "name", "particles" }, { "template", "Vec3" },
                                                            { "position", "0 0 0  1.5 0 0" }, { "velocity", "0 0 0  -1 0 0" } });
        simpleapi::createObject(root, "UniformMass", { { "name", "mass" }, { "vertexMass", "1" } });
        simpleapi::createObject(root, "SpringForceField", { { "name", "spring" }, { "spring", "0 1 100 0 1" } });
        simpleapi::createObject(root, "FixedProjectiveConstraint", { { "indices", "0" } });

        simulation::node::initRoot(root.get());
        mappingGraph.build(root.get());

        particles = dynamic_cast<MechanicalObject3D*>(root->getMechanicalState());
        linearSolver = root->get<core::behavior::LinearSolver>();
        ASSERT_NE(particles, nullptr);
        ASSERT_NE(linearSolver, nullptr);
    }

    SReal position(int particle) const { return particles->readPositions()[particle][0]; }
    SReal velocity(int particle) const { return particles->readVelocities()[particle][0]; }
    SReal force(int particle) const { return particles->readForces()[particle][0]; }
};

}  // namespace


/// Lesson 1: the energy of the scene
TEST_F(Tutorial, Lesson1_Energy)
{
    expression::Context context(mappingGraph);

    const auto x = context.point();      // the positions of the scene
    const auto E = context.potential(x); // the total energy: nothing is computed yet

    expression::Program program(context);
    const SReal energy = program.evaluate(E); // calls getPotentialEnergy on the spring and the mass

    EXPECT_NEAR(energy, 12.5, 1e-12);
    EXPECT_EQ(expression::formula(E), "E = mass(x) + spring(x)\n");
}

/// Lesson 2: the forces
TEST_F(Tutorial, Lesson2_Forces)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto E = context.potential(x);

    const auto g = expression::gradient(E, x); // the gradient of the energy: g = -forces
    const auto f = context.cotangent("f");     // the forces of the scene

    expression::Program program(context);
    program.assign(f, -g); // calls addForce on the spring and the mass

    EXPECT_NEAR(force(0), 50, 1e-12);
    EXPECT_NEAR(force(1), -50, 1e-12);
    EXPECT_EQ(expression::formula(g, "g"), "g = grad spring(x) + grad mass(x)\n");
}

/// Lesson 3: moving the scene
TEST_F(Tutorial, Lesson3_MovingTheScene)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent(); // the velocities of the scene

    expression::Program program(context);
    program.assign(x, expression::retract(x, h * v)); // x <- x + h v

    EXPECT_NEAR(position(1), 1.4, 1e-12);
}

/// Lesson 4: operators
TEST_F(Tutorial, Lesson4_Operators)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto g = expression::gradient(context.potential(x), x);

    const auto H = expression::gradient(g, x); // the Hessian: a LinearOperator, H = -stiffness
    const auto M = context.metric(x);          // the mass

    expression::Program program(context);
    const SReal curvature = program.evaluate(expression::dot(H(v), v)); // v^T H v
    const SReal kineticEnergy = 0.5 * program.evaluate(expression::dot(M(v), v));

    EXPECT_EQ(expression::formula(H, "H"), "H(dx) = hess spring(x) dx + hess mass(x) dx\n");
    EXPECT_EQ(expression::formula(M, "M"), "M(dt) = M_mass(x) dt\n");
    EXPECT_NEAR(curvature, 100, 1e-12);
    EXPECT_NEAR(kineticEnergy, 0.5, 1e-12);
}

/// Lesson 5: running statements together
TEST_F(Tutorial, Lesson5_RunningStatementsTogether)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto E = context.potential(x);
    const auto g = expression::gradient(E, x);
    const auto f = context.cotangent("f");

    expression::Program program(context);

    // two runs: the components are called twice
    program.assign(f, -g);
    const SReal squaredNormAlone = program.squaredNorm(g);
    EXPECT_EQ(program.numberOfComponentCalls(), 4u); // addForce of the spring and of the mass, twice

    // one run: g is computed once
    const expression::Statements statements { expression::assign(f, -g), expression::evaluate(expression::squaredNorm(f)) };
    program.run(statements);
    const SReal squaredNorm = program.value(expression::squaredNorm(f));
    EXPECT_EQ(program.numberOfComponentCalls(), 6u);

    EXPECT_NEAR(squaredNormAlone, 2 * 50 * 50, 1e-9);
    EXPECT_NEAR(squaredNorm, 2 * 50 * 50, 1e-9);

    const std::string plan = expression::toString(program.plan(statements));
    EXPECT_NE(plan.find("2 component calls"), std::string::npos);
}

/// Lesson 6: solving a linear system
TEST_F(Tutorial, Lesson6_LinearSystem)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto g = expression::gradient(context.potential(x), x);
    const auto H = expression::gradient(g, x);
    const auto M = context.metric(x);

    // (M + h^2 H) dv = -h (g + h H v)
    const auto A = M + h * h * H;
    const auto b = context.newCotangent("b"); // owned by the program
    const auto dv = context.newTangent("dv");

    expression::Program program(context);
    expression::LinearSystem system(program, A, linearSolver);

    program.run({ expression::assign(b, context.project(-h * (g + h * H(v)))), expression::linearize(A) });
    system.assemble();
    system.solve(b, dv);

    EXPECT_EQ(expression::formula(A, "A"), "A(seed) = M_mass(x) seed + 0.01*(hess spring(x) seed + hess mass(x) seed)\n");
    program.run({ expression::assign(v, v + dv) });

    // particle 1: (1 + 0.01 * 100) dv = -0.1 (50 + 0.1 * 100 * -1) -> dv = -2
    EXPECT_NEAR(velocity(1), -3, 1e-9);
    EXPECT_NEAR(velocity(0), 0, 1e-12); // fixed
}

/// Lesson 7: a time step, run many times
TEST_F(Tutorial, Lesson7_TimeSteps)
{
    // built once
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto g = expression::gradient(context.potential(x), x);
    const auto H = expression::gradient(g, x);
    const auto A = context.metric(x) + h * h * H;
    const auto b = context.newCotangent("b");
    const auto dv = context.newTangent("dv");

    expression::Program program(context);
    expression::LinearSystem system(program, A, linearSolver);

    const expression::Statements rightHandSide { expression::assign(b, context.project(-h * (g + h * H(v)))),
                                                 expression::linearize(A) };
    const expression::Statements update { expression::assign(v, v + dv),
                                          expression::assign(x, expression::retract(x, h * v)) };

    // at each time step
    for (int step = 0; step < 3; ++step)
    {
        program.run(rightHandSide);
        system.assemble();
        system.solve(b, dv);
        program.run(update);
    }

    // the same steps for the elongation e of the spring: (m + h^2 k) dv = -h (k e + h k v)
    SReal elongation = 0.5;
    SReal speed = -1;
    for (int step = 0; step < 3; ++step)
    {
        speed += -h * (stiffness * elongation + h * stiffness * speed) / (mass + h * h * stiffness);
        elongation += h * speed;
    }
    EXPECT_NEAR(velocity(1), speed, 1e-9);
    EXPECT_NEAR(position(1), 1 + elongation, 1e-9);
}

}  // namespace sofa
