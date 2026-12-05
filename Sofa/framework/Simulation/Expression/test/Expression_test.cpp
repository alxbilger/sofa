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
#include <gtest/gtest.h>
#include <sofa/component/mapping/nonlinear/SquareMapping.h>
#include <sofa/component/statecontainer/MechanicalObject.h>
#include <sofa/core/MechanicalParams.h>
#include <sofa/core/behavior/ForceField.h>
#include <sofa/defaulttype/VecTypes.h>
#include <sofa/simulation/MappingGraph.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>
#include <sofa/simulation/expression/Expressions.h>

#include <iostream>

namespace sofa
{

namespace
{

using DataTypes1D = defaulttype::Vec1Types;
using Coord1D = DataTypes1D::Coord;
using Deriv1D = DataTypes1D::Deriv;
using MechanicalObject1D = component::statecontainer::MechanicalObject<DataTypes1D>;
namespace expression = simulation::expression;

/**
 * @brief Scalar function psi(y; r) = 1/2 a (y - p)^2, with a dissipative term d r in its
 * generalized gradient:  g(y, r) = a (y - p) + d r.
 *
 * SOFA convention: addForce computes -g, addDForce computes -(kFactor a + bFactor d) dy.
 */
class QuadraticFunction : public core::behavior::ForceField<DataTypes1D>
{
public:
    SOFA_CLASS(QuadraticFunction, SOFA_TEMPLATE(core::behavior::ForceField, DataTypes1D));

    SReal a { 1 }, p { 0 }, d { 0 };
    int nbAddForce { 0 };

    void addForce(const core::MechanicalParams*, DataVecDeriv& f, const DataVecCoord& x, const DataVecDeriv& v) override
    {
        ++nbAddForce;
        auto F = helper::getWriteAccessor(f);
        const auto X = helper::getReadAccessor(x);
        const auto V = helper::getReadAccessor(v);
        for (std::size_t i = 0; i < X.size(); ++i)
        {
            F[i][0] -= a * (X[i][0] - p) + (i < V.size() ? d * V[i][0] : 0);
        }
    }

    SReal getPotentialEnergy(const core::MechanicalParams*, const DataVecCoord& x) const override
    {
        SReal e = 0;
        for (const auto& xi : helper::getReadAccessor(x))
        {
            e += 0.5 * a * (xi[0] - p) * (xi[0] - p);
        }
        return e;
    }

protected:
    void doAddDForce(const core::MechanicalParams* mparams, const AddDForceVectors& vectors) override
    {
        auto DF = helper::getWriteAccessor(vectors.df);
        const auto DX = helper::getReadAccessor(vectors.dx);
        const SReal k = mparams->kFactor();
        const SReal b = mparams->bFactor();
        for (std::size_t i = 0; i < DX.size(); ++i)
        {
            DF[i][0] -= (k * a + b * d) * DX[i][0];
        }
    }
};

/**
 * Example of the design:
 *
 *   X (root, x = 2)  --- psi1(x; r) = 1/2 a (x - p)^2, dissipation d
 *   |
 *   SquareMapping phi(x) = x^2
 *   |
 *   Y                --- psi2(y)    = 1/2 b (y - q)^2
 *
 * Psi(x)  = 1/2 a (x - p)^2 + 1/2 b (x^2 - q)^2
 * g(x, r) = a (x - p) + d r + b (x^2 - q) 2x                     (= -force)
 * H(x)    = a + b (2x)(2x) + b (x^2 - q) 2                       (= -stiffness)
 *               \___________/  \________________/
 *               J^T H2 J        PullbackDerivative: c . d2phi, with c = g2 = b (y - q)
 * dg/dr   = d                                                     (= -damping)
 */
class ExpressionTest : public ::testing::Test
{
protected:
    static constexpr SReal a = 3, p = 0.5, d = 0.25, b = 5, q = 1, x0 = 2, r0 = 0.7;

    simulation::Node::SPtr root;
    MechanicalObject1D::SPtr moX, moY;
    QuadraticFunction::SPtr forceX; ///< psi1
    simulation::MappingGraph mappingGraph;
    core::MechanicalParams mparams { *core::ExecParams::defaultInstance() };

    void SetUp() override
    {
        root = simulation::getSimulation()->createNewNode("root");
        auto nodeX = root->createChild("X");
        auto nodeY = nodeX->createChild("Y");

        moX = core::objectmodel::New<MechanicalObject1D>();
        moX->setName("x");
        moX->resize(1);
        nodeX->addObject(moX);
        auto psi1 = core::objectmodel::New<QuadraticFunction>();
        psi1->setName("psi1");
        psi1->a = a; psi1->p = p; psi1->d = d;
        nodeX->addObject(psi1);
        forceX = psi1;

        moY = core::objectmodel::New<MechanicalObject1D>();
        moY->setName("y");
        moY->resize(1);
        nodeY->addObject(moY);
        auto phi = core::objectmodel::New<component::mapping::nonlinear::SquareMapping<DataTypes1D, DataTypes1D>>();
        phi->setName("phi");
        phi->setFrom(moX.get());
        phi->setTo(moY.get());
        phi->d_geometricStiffness.beginEdit()->setSelectedItem(1); // "Exact"
        phi->d_geometricStiffness.endEdit();
        nodeY->addObject(phi);
        auto psi2 = core::objectmodel::New<QuadraticFunction>();
        psi2->setName("psi2");
        psi2->a = b; psi2->p = q;
        nodeY->addObject(psi2);

        root->init(core::ExecParams::defaultInstance());
        mappingGraph.build(root.get());

        for (auto* mo : {moX.get(), moY.get()})
        {
            mo->vRealloc(&mparams, core::vec_id::write_access::dx);
            mo->vRealloc(&mparams, core::vec_id::write_access::force);
        }
        (*moX->writePositions())[0] = Coord1D(x0);
        helper::getWriteAccessor(*moX->write(core::vec_id::write_access::velocity))[0] = Deriv1D(r0);
    }

    SReal readX(core::ConstVecDerivId id) const
    {
        return helper::getReadAccessor(*moX->read(id))[0][0];
    }
    void writeX(core::VecDerivId id, SReal value)
    {
        helper::getWriteAccessor(*moX->write(id))[0] = Deriv1D(value);
    }
};

/// The position of the first task with this action, calling this component (any task if the name is empty).
int positionOfTask(const expression::Plan& plan, expression::Task::Action action, const std::string& componentName = "")
{
    for (std::size_t position = 0; position < plan.tasks.size(); ++position)
    {
        const expression::Task& task = plan.tasks[position];
        if (task.action != action)
        {
            continue;
        }

        const core::objectmodel::Base* component = nullptr;
        if (task.node && task.node->mapping)
        {
            component = task.node->mapping;
        }
        else if (task.node && task.node->scalarFunction)
        {
            component = task.node->scalarFunction;
        }
        else if (task.node && task.node->metric)
        {
            component = task.node->metric;
        }

        if (componentName.empty() || (component && component->getName() == componentName))
        {
            return static_cast<int>(position);
        }
    }
    return -1;
}

/// Does the task wait for the other one, directly or through other tasks?
bool waitsFor(const expression::Plan& plan, int task, int other)
{
    for (const int dependency : plan.dependencies[task])
    {
        if (dependency == other || waitsFor(plan, dependency, other))
        {
            return true;
        }
    }
    return false;
}

TEST_F(ExpressionTest, GradientAndHessianOfComposite)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();          // bound to position
    const auto E = context.potential(x);     // nothing is evaluated
    const auto g = expression::gradient(E, x);       // cotangent: -force
    const auto H = expression::gradient(g, x);       // lazy operator: -stiffness

    expression::Program program(context);

    const SReal expectedE = 0.5 * a * (x0 - p) * (x0 - p) + 0.5 * b * (x0 * x0 - q) * (x0 * x0 - q);
    const SReal expectedG = a * (x0 - p) + b * (x0 * x0 - q) * 2 * x0;
    const SReal expectedH = a + b * 4 * x0 * x0 + b * (x0 * x0 - q) * 2;

    EXPECT_NEAR(program.evaluate(E), expectedE, 1e-12);

    program.assign(context.cotangent("f"), g); // f is bound to vec_id::force
    EXPECT_NEAR(readX(core::vec_id::read_access::force), expectedG, 1e-12);

    // matrix-free application: H dx
    writeX(core::vec_id::write_access::dx, 1.0);
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force), expectedH, 1e-12);

    // a second application reuses the linearization
    const auto callsBefore = program.numberOfComponentCalls();
    writeX(core::vec_id::write_access::dx, 2.0);
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force), 2 * expectedH, 1e-12);
    EXPECT_EQ(program.numberOfComponentCalls() - callsBefore, 5u); // applyJ, addDForce x2, applyJT, applyDJT
}

TEST_F(ExpressionTest, DerivativeWithRespectToRate)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto r = context.tangent();        // bound to velocity
    const auto E = context.potential(x, r);
    const auto g = expression::gradient(E, x);       // includes the dissipative term d r
    const auto B = expression::gradient(g, r);       // -damping

    expression::Program program(context);
    program.assign(context.cotangent("f"), g); // f is bound to vec_id::force
    EXPECT_NEAR(readX(core::vec_id::read_access::force),
                a * (x0 - p) + d * r0 + b * (x0 * x0 - q) * 2 * x0, 1e-12);

    writeX(core::vec_id::write_access::dx, 1.0);
    program.apply(B, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force), d, 1e-12);

    // The rate of Y is J(x) r, whose derivative with respect to x has no rule:
    // by default, asking for gradient(g, x) fails instead of silently dropping the term...
    EXPECT_THROW(expression::gradient(g, x), expression::MissingRuleError);

    // ... unless the user accepts to neglect it (what SOFA does implicitly today)
    sofa::type::vector<std::string> neglected;
    const auto H = expression::gradient(g, x, { expression::MissingRulePolicy::Neglect, &neglected });
    EXPECT_FALSE(neglected.empty());
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force), a + b * 4 * x0 * x0 + b * (x0 * x0 - q) * 2, 1e-12);
}

TEST_F(ExpressionTest, LinearCombinationOfOperators)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto r = context.tangent();
    const auto g = expression::gradient(context.potential(x, r), x);
    const auto H = expression::gradient(g, x, { expression::MissingRulePolicy::Neglect, nullptr });
    const auto B = expression::gradient(g, r);

    constexpr SReal h = 0.01;
    const auto A = h * B + (h * h) * H;  // e.g. the operator of an implicit time step (without inertia)

    expression::Program program(context);
    writeX(core::vec_id::write_access::dx, 1.0);
    program.apply(A, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force),
                h * d + h * h * (a + b * 4 * x0 * x0 + b * (x0 * x0 - q) * 2), 1e-12);
}

TEST_F(ExpressionTest, ThirdOrderHasNoRule)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto H = expression::gradient(expression::gradient(context.potential(x), x), x);

    // d/dx (H t) requires third derivatives of the components
    const auto t = context.tangent("t");
    EXPECT_THROW(expression::gradient(H(t), x), expression::MissingRuleError);
}

TEST_F(ExpressionTest, PlanThroughAMapping)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent("v");
    const auto f = context.cotangent("f");
    const auto H = expression::gradient(expression::gradient(context.potential(x), x), x);

    expression::Program program(context);
    const auto& plan = program.plan({ expression::assign(f, H(v)) });
    const int vectorOfF = plan.tasks.back().output;

    // H v = J^T hess psi2(y) J v + dJ^T[grad psi2(y)] v + hess psi1(x) v: the three terms add
    // their value directly into f
    const int pullback = positionOfTask(plan, expression::Task::Action::ApplyJT, "phi");
    const int geometricStiffness = positionOfTask(plan, expression::Task::Action::ApplyDJT, "phi");
    const int stiffnessOfPsi1 = positionOfTask(plan, expression::Task::Action::AddDForce, "psi1");
    ASSERT_GE(pullback, 0);
    ASSERT_GE(geometricStiffness, 0);
    ASSERT_GE(stiffnessOfPsi1, 0);
    EXPECT_EQ(plan.tasks[pullback].output, vectorOfF);
    EXPECT_EQ(plan.tasks[geometricStiffness].output, vectorOfF);
    EXPECT_EQ(plan.tasks[stiffnessOfPsi1].output, vectorOfF);

    // psi1 is prepared by addForce before addDForce, although only the derivative of its gradient is used
    const int forceOfPsi1 = positionOfTask(plan, expression::Task::Action::AddForce, "psi1");
    ASSERT_GE(forceOfPsi1, 0);
    EXPECT_LT(forceOfPsi1, stiffnessOfPsi1);

    // the geometric stiffness of phi is prepared by updateK, with the gradient of psi2
    const int updateK = positionOfTask(plan, expression::Task::Action::UpdateK, "phi");
    ASSERT_GE(updateK, 0);
    EXPECT_LT(updateK, geometricStiffness);

    // apply, applyJ, updateK, applyJT, applyDJT of phi; addForce, addDForce of psi1 and psi2
    std::size_t numberOfComponentCalls = 0;
    for (const auto& task : plan.tasks)
    {
        numberOfComponentCalls += task.callsAComponent() ? 1 : 0;
    }
    EXPECT_EQ(numberOfComponentCalls, 9u);
}

TEST_F(ExpressionTest, TasksThroughAMapping)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent("v");
    const auto f = context.cotangent("f");
    const auto H = expression::gradient(expression::gradient(context.potential(x), x), x);

    expression::Program program(context);
    const auto& plan = program.plan({ expression::assign(f, H(v)) });

    // psi1 (on X) and psi2 (on Y) are independent: their forces can be computed in parallel
    const int forceOfPsi1 = positionOfTask(plan, expression::Task::Action::AddForce, "psi1");
    const int forceOfPsi2 = positionOfTask(plan, expression::Task::Action::AddForce, "psi2");
    ASSERT_GE(forceOfPsi1, 0);
    ASSERT_GE(forceOfPsi2, 0);
    EXPECT_FALSE(waitsFor(plan, forceOfPsi1, forceOfPsi2));
    EXPECT_FALSE(waitsFor(plan, forceOfPsi2, forceOfPsi1));

    // psi2 is called at y = phi(x): after apply
    const int apply = positionOfTask(plan, expression::Task::Action::Apply, "phi");
    ASSERT_GE(apply, 0);
    EXPECT_TRUE(waitsFor(plan, forceOfPsi2, apply));

    // the calls of phi keep their order: phi keeps data from one call to the next
    const int updateK = positionOfTask(plan, expression::Task::Action::UpdateK, "phi");
    const int geometricStiffness = positionOfTask(plan, expression::Task::Action::ApplyDJT, "phi");
    EXPECT_TRUE(waitsFor(plan, geometricStiffness, updateK));

    // the additions into f keep the order of the plan
    const int pullback = positionOfTask(plan, expression::Task::Action::ApplyJT, "phi");
    const int stiffnessOfPsi1 = positionOfTask(plan, expression::Task::Action::AddDForce, "psi1");
    EXPECT_TRUE(waitsFor(plan, geometricStiffness, pullback));
    EXPECT_TRUE(waitsFor(plan, stiffnessOfPsi1, geometricStiffness));

    // only the direct dependencies are listed, and the graph has one edge per dependency
    std::size_t numberOfDependencies = 0;
    for (std::size_t task = 0; task < plan.tasks.size(); ++task)
    {
        for (const int dependency : plan.dependencies[task])
        {
            EXPECT_LT(dependency, static_cast<int>(task));
            for (const int otherDependency : plan.dependencies[task])
            {
                EXPECT_FALSE(otherDependency != dependency && waitsFor(plan, otherDependency, dependency));
            }
            ++numberOfDependencies;
        }
    }
    const std::string dot = expression::toDot(plan);
    EXPECT_EQ(dot.rfind("digraph plan {", 0), 0u);
    std::size_t numberOfEdges = 0;
    for (std::size_t arrow = dot.find("->"); arrow != std::string::npos; arrow = dot.find("->", arrow + 2))
    {
        ++numberOfEdges;
    }
    EXPECT_EQ(numberOfEdges, numberOfDependencies);
}

TEST_F(ExpressionTest, VectorsAreAllocatedOnlyOnTheStatesOfTheirValue)
{
    // number of tangent/cotangent vectors allocated in a state (they are allocated contiguously)
    const auto nbVectors = [](MechanicalObject1D& mo)
    {
        core::VecDerivId id(core::VecDerivId::V_FIRST_DYNAMIC_INDEX);
        mo.vAvail(core::ExecParams::defaultInstance(), id);
        return id.index;
    };
    const auto onX = nbVectors(*moX);
    const auto onY = nbVectors(*moY);

    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto g = expression::gradient(context.potential(x), x); // g = J_phi(x)^T grad psi2(y) + grad psi1(x)
    {
        expression::Program program(context);
        program.squaredNorm(g);

        // on X: the zero rate of psi1, and g (both terms are added directly into it)
        EXPECT_EQ(nbVectors(*moX) - onX, 2u);
        // on Y: the zero rate of psi2, and grad psi2(y)
        EXPECT_EQ(nbVectors(*moY) - onY, 2u);
    }

    // freed with the program
    EXPECT_EQ(nbVectors(*moX), onX);
    EXPECT_EQ(nbVectors(*moY), onY);
}

TEST_F(ExpressionTest, OneRunCallsAddForceOnceForTheValueAndTheLinearization)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto g = expression::gradient(context.potential(x), x);
    const auto H = expression::gradient(g, x);
    const auto Hv = H(context.tangent("v"));

    // hess psi1(x) needs psi1 linearized at x: the call of addForce computing g does it
    expression::Program program(context);
    program.run({ expression::evaluate(expression::squaredNorm(g)), expression::evaluate(expression::squaredNorm(Hv)) });
    EXPECT_EQ(forceX->nbAddForce, 1);
    EXPECT_NEAR(std::sqrt(program.value(expression::squaredNorm(Hv))),
                std::abs((a + b * 4 * x0 * x0 + b * (x0 * x0 - q) * 2) * r0), 1e-12);
}

TEST_F(ExpressionTest, FormulasThroughAMapping)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent("v");
    const auto E = context.potential(x);
    const auto g = expression::gradient(E, x);
    const auto H = expression::gradient(g, x);
    const auto B = expression::gradient(expression::gradient(context.potential(x, v), x), v);

    EXPECT_EQ(expression::formula(E),
        "E = psi1(x) + psi2(y)\n"
        "  where\n"
        "    y = phi(x)\n");
    EXPECT_EQ(expression::formula(g, "g"),
        "g = J_phi(x)^T grad psi2(y) + grad psi1(x)\n"
        "  where\n"
        "    y = phi(x)\n");
    EXPECT_EQ(expression::formula(H, "H"),
        "H(dx) = J_phi(x)^T hess psi2(y) dx_y + dJ_phi(x)^T[grad psi2(y)] dx + hess psi1(x) dx\n"
        "  where\n"
        "    y    = phi(x)\n"
        "    dx_y = J_phi(x) dx\n");
    EXPECT_EQ(expression::formula(B, "B"),
        "B(dv) = J_phi(x)^T d_r grad psi2(y; v_y) dv_y + d_r grad psi1(x; v) dv\n"
        "  where\n"
        "    y    = phi(x)\n"
        "    v_y  = J_phi(x) v\n"
        "    dv_y = J_phi(x) dv\n");
}

}  // namespace

}  // namespace sofa
