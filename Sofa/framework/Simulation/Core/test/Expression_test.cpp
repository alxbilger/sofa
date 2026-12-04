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
namespace expr = simulation::expression;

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

TEST_F(ExpressionTest, GradientAndHessianOfComposite)
{
    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();          // bound to position
    const auto E = ctx.potential(x);     // nothing is evaluated
    const auto g = expr::grad(E, x);       // cotangent: -force
    const auto H = expr::grad(g, x);       // lazy operator: -stiffness

    std::cout << "--- E\n" << E.toString()
              << "--- g = grad(E, x)\n" << g.toString()
              << "--- H = grad(g, x)\n" << H.toString()
              << "--- tasks of H.apply\n" << expr::Program::describe(H);

    expr::Program program(ctx);

    const SReal expectedE = 0.5 * a * (x0 - p) * (x0 - p) + 0.5 * b * (x0 * x0 - q) * (x0 * x0 - q);
    const SReal expectedG = a * (x0 - p) + b * (x0 * x0 - q) * 2 * x0;
    const SReal expectedH = a + b * 4 * x0 * x0 + b * (x0 * x0 - q) * 2;

    EXPECT_NEAR(program.evaluate(E), expectedE, 1e-12);

    program.assign(ctx.cotangent("f"), g); // f is bound to vec_id::force
    EXPECT_NEAR(readX(core::vec_id::read_access::force), expectedG, 1e-12);

    // matrix-free application: H dx
    writeX(core::vec_id::write_access::dx, 1.0);
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force), expectedH, 1e-12);

    // a second application re-executes only the tasks depending on the seed
    const auto tasksBefore = program.nbExecutedTasks();
    writeX(core::vec_id::write_access::dx, 2.0);
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force), 2 * expectedH, 1e-12);
    std::cout << "tasks for the first evaluations: " << tasksBefore
              << ", for one more application of H: " << program.nbExecutedTasks() - tasksBefore << "\n";
}

TEST_F(ExpressionTest, DerivativeWithRespectToRate)
{
    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();
    const auto r = ctx.tangent();        // bound to velocity
    const auto E = ctx.potential(x, r);
    const auto g = expr::grad(E, x);       // includes the dissipative term d r
    const auto B = expr::grad(g, r);       // -damping

    expr::Program program(ctx);
    program.assign(ctx.cotangent("f"), g); // f is bound to vec_id::force
    EXPECT_NEAR(readX(core::vec_id::read_access::force),
                a * (x0 - p) + d * r0 + b * (x0 * x0 - q) * 2 * x0, 1e-12);

    writeX(core::vec_id::write_access::dx, 1.0);
    program.apply(B, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force), d, 1e-12);

    // The rate of Y is J(x) r, whose derivative with respect to x has no rule:
    // by default, asking for grad(g, x) fails instead of silently dropping the term...
    EXPECT_THROW(expr::grad(g, x), expr::MissingRuleError);

    // ... unless the user accepts to neglect it (what SOFA does implicitly today)
    sofa::type::vector<std::string> neglected;
    const auto H = expr::grad(g, x, { expr::MissingRulePolicy::Neglect, &neglected });
    EXPECT_FALSE(neglected.empty());
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force), a + b * 4 * x0 * x0 + b * (x0 * x0 - q) * 2, 1e-12);
}

TEST_F(ExpressionTest, LinearCombinationOfOperators)
{
    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();
    const auto r = ctx.tangent();
    const auto g = expr::grad(ctx.potential(x, r), x);
    const auto H = expr::grad(g, x, { expr::MissingRulePolicy::Neglect, nullptr });
    const auto B = expr::grad(g, r);

    constexpr SReal h = 0.01;
    const auto A = h * B + (h * h) * H;  // e.g. the operator of an implicit time step (without inertia)

    expr::Program program(ctx);
    writeX(core::vec_id::write_access::dx, 1.0);
    program.apply(A, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force),
                h * d + h * h * (a + b * 4 * x0 * x0 + b * (x0 * x0 - q) * 2), 1e-12);
}

TEST_F(ExpressionTest, ThirdOrderHasNoRule)
{
    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();
    const auto H = expr::grad(expr::grad(ctx.potential(x), x), x);

    // d/dx (H t) requires third derivatives of the components
    const auto t = ctx.tangent("t");
    EXPECT_THROW(expr::grad(H(t), x), expr::MissingRuleError);
}

TEST_F(ExpressionTest, ExecutionPlanThroughAMapping)
{
    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();
    const auto H = expr::grad(expr::grad(ctx.potential(x), x), x);
    const auto plan = expr::Program::executionPlan(H, "H");

    const auto contains = [&](const std::string& line) { return plan.find(line) != std::string::npos; };
    EXPECT_TRUE(contains("  inputs: x (point), dx (tangent, operator input)\n"));
    EXPECT_TRUE(contains("    1. y = phi(x)\n         phi.apply(out: y, in: x)\n"));
    EXPECT_TRUE(contains(" *  3. dx_y = J_phi(x) dx   (uses the linearization of step 1)\n"
                         "         phi.applyJ(out: dx_y, in: dx)\n"));
    EXPECT_TRUE(contains("psi2.addDForce(df: c1, dx: dx_y, x: y, v: zero_y)   with kFactor = -1, bFactor = 0\n"));
    EXPECT_TRUE(contains("    6. prepare dJ_phi(x)^T[g_psi2]   (uses the linearization of step 1)\n"
                         "         phi.updateK(childForce: g_psi2)\n"));

    // the three terms of the sum add their value directly into its vector (fusion)
    EXPECT_TRUE(contains(" *  9. H(dx) = J_phi(x)^T c1 + dJ_phi(x)^T[g_psi2] dx + hess psi1(x) dx\n"
                         "         resetVec(H(dx))\n"
                         "         phi.applyJT(out: H(dx), in: c1)\n"
                         "         phi.applyDJT(out: H(dx), childForce: g_psi2)   with dx = dx, f = g_psi2, kFactor = 1\n"
                         "         psi1.addDForce(df: H(dx), dx: dx, x: x, v: zero_x)   with kFactor = -1, bFactor = 0\n"));
    EXPECT_TRUE(contains("9 steps, 9 component calls, 8 vectors"));
    std::cout << plan;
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

    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();
    const auto g = expr::grad(ctx.potential(x), x); // g = J_phi(x)^T grad psi2(y) + grad psi1(x)
    {
        expr::Program program(ctx);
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

TEST_F(ExpressionTest, AGradientAddedIntoASumStillLinearizesItsComponent)
{
    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();
    const auto g = expr::grad(ctx.potential(x), x);
    const auto H = expr::grad(g, x);

    expr::Program program(ctx);
    program.squaredNorm(g); // grad psi1(x) is added directly into g: it has no vector of its own
    const int nbAddForce = forceX->nbAddForce;

    // hess psi1(x) needs psi1 linearized at x: the call of addForce for g did it
    const SReal Hv = std::sqrt(program.squaredNorm(H(ctx.tangent("v"))));
    EXPECT_EQ(forceX->nbAddForce, nbAddForce);
    EXPECT_NEAR(Hv, std::abs((a + b * 4 * x0 * x0 + b * (x0 * x0 - q) * 2) * r0), 1e-12);
}

TEST_F(ExpressionTest, FormulasThroughAMapping)
{
    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();
    const auto v = ctx.tangent("v");
    const auto E = ctx.potential(x);
    const auto g = expr::grad(E, x);
    const auto H = expr::grad(g, x);
    const auto B = expr::grad(expr::grad(ctx.potential(x, v), x), v);

    EXPECT_EQ(expr::formula(E),
        "E = psi1(x) + psi2(y)\n"
        "  where\n"
        "    y = phi(x)\n");
    EXPECT_EQ(expr::formula(g, "g"),
        "g = J_phi(x)^T grad psi2(y) + grad psi1(x)\n"
        "  where\n"
        "    y = phi(x)\n");
    EXPECT_EQ(expr::formula(H, "H"),
        "H(dx) = J_phi(x)^T hess psi2(y) dx_y + dJ_phi(x)^T[grad psi2(y)] dx + hess psi1(x) dx\n"
        "  where\n"
        "    y    = phi(x)\n"
        "    dx_y = J_phi(x) dx\n");
    EXPECT_EQ(expr::formula(B, "B"),
        "B(dv) = J_phi(x)^T d_r grad psi2(y; v_y) dv_y + d_r grad psi1(x; v) dv\n"
        "  where\n"
        "    y    = phi(x)\n"
        "    v_y  = J_phi(x) v\n"
        "    dv_y = J_phi(x) dv\n");
}

}  // namespace

}  // namespace sofa
