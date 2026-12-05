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

    // a second application reuses the linearization
    const auto callsBefore = program.nbComponentCalls();
    writeX(core::vec_id::write_access::dx, 2.0);
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_NEAR(readX(core::vec_id::read_access::force), 2 * expectedH, 1e-12);
    EXPECT_EQ(program.nbComponentCalls() - callsBefore, 5u); // applyJ, addDForce x2, applyJT, applyDJT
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

TEST_F(ExpressionTest, PlanThroughAMapping)
{
    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();
    const auto v = ctx.tangent("v");
    const auto f = ctx.cotangent("f");
    const auto H = expr::grad(expr::grad(ctx.potential(x), x), x);

    expr::Program program(ctx);
    // the three terms of H v add their value directly into f. psi1 is linearized by addForce
    // (12.) before addDForce (16.), although only the derivative of its gradient is used.
    EXPECT_EQ(expr::toString(program.plan({ expr::assign(f, H(v)) })),
        "f <- J_phi(x)^T hess psi2(y) v_y + dJ_phi(x)^T[grad psi2(y)] v + hess psi1(x) v\n"
        "  where\n"
        "    y   = phi(x)\n"
        "    v_y = J_phi(x) v\n"
        "    1. phi.apply(out: y, in: x)\n"
        "    2. resetVec(zero_y)\n"
        "    3. resetVec(g_psi2)\n"
        "    4. psi2.addForce(f: g_psi2, x: y, v: zero_y)\n"
        "    5. vOp(g_psi2 = -g_psi2)\n"
        "    6. phi.applyJ(out: v_y, in: v)\n"
        "    7. resetVec(c1)\n"
        "    8. psi2.addDForce(df: c1, dx: v_y, x: y, v: zero_y, kFactor: -1, bFactor: 0)\n"
        "    9. phi.updateK(childForce: g_psi2)\n"
        "   10. resetVec(g_psi1)\n"
        "   11. resetVec(zero_x)\n"
        "   12. psi1.addForce(f: g_psi1, x: x, v: zero_x)\n"
        "   13. resetVec(f)\n"
        "   14. phi.applyJT(out: f, in: c1)\n"
        "   15. phi.applyDJT(out: f, childForce: g_psi2, dx: v, kFactor: 1)\n"
        "   16. psi1.addDForce(df: f, dx: v, x: x, v: zero_x, kFactor: -1, bFactor: 0)\n"
        "  where\n"
        "    y      = phi(x)\n"
        "    zero_y = 0\n"
        "    g_psi2 = grad psi2(y)\n"
        "    v_y    = J_phi(x) v\n"
        "    c1     = hess psi2(y) v_y\n"
        "    g_psi1 = grad psi1(x)\n"
        "    zero_x = 0\n"
        "  16 instructions, 9 component calls, 6 temporary vectors (x: 2, y: 4)\n");
}

TEST_F(ExpressionTest, TasksThroughAMapping)
{
    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();
    const auto v = ctx.tangent("v");
    const auto f = ctx.cotangent("f");
    const auto H = expr::grad(expr::grad(ctx.potential(x), x), x);

    expr::Program program(ctx);
    const auto& plan = program.plan({ expr::assign(f, H(v)) });
    EXPECT_EQ(expr::tasksToString(plan),
        "f <- J_phi(x)^T hess psi2(y) v_y + dJ_phi(x)^T[grad psi2(y)] v + hess psi1(x) v\n"
        "  where\n"
        "    y   = phi(x)\n"
        "    v_y = J_phi(x) v\n"
        "    1. phi.apply(out: y, in: x)\n"
        "    2. resetVec(zero_y)\n"
        "    3. resetVec(g_psi2)\n"
        "    4. psi2.addForce(f: g_psi2, x: y, v: zero_y)                                   after 1, 2, 3\n"
        "    5. vOp(g_psi2 = -g_psi2)                                                       after 4\n"
        "    6. phi.applyJ(out: v_y, in: v)                                                 after 1\n"
        "    7. resetVec(c1)\n"
        "    8. psi2.addDForce(df: c1, dx: v_y, x: y, v: zero_y, kFactor: -1, bFactor: 0)   after 4, 6, 7\n"
        "    9. phi.updateK(childForce: g_psi2)                                             after 5, 6\n"
        "   10. resetVec(g_psi1)\n"
        "   11. resetVec(zero_x)\n"
        "   12. psi1.addForce(f: g_psi1, x: x, v: zero_x)                                   after 10, 11\n"
        "   13. resetVec(f)\n"
        "   14. phi.applyJT(out: f, in: c1)                                                 after 8, 9, 13\n"
        "   15. phi.applyDJT(out: f, childForce: g_psi2, dx: v, kFactor: 1)                 after 14\n"
        "   16. psi1.addDForce(df: f, dx: v, x: x, v: zero_x, kFactor: -1, bFactor: 0)      after 12, 15\n"
        "  16 tasks in 7 stages:\n"
        "    stage 1: 1, 2, 3, 7, 10, 11, 13\n"
        "    stage 2: 4, 6, 12\n"
        "    stage 3: 5, 8\n"
        "    stage 4: 9\n"
        "    stage 5: 14\n"
        "    stage 6: 15\n"
        "    stage 7: 16\n");
    EXPECT_EQ(expr::toDot(plan),
        "digraph plan {\n"
        "  node [shape=box, fontname=\"monospace\"];\n"
        "  t1 [label=\"1. phi.apply(out: y, in: x)\", style=bold];\n"
        "  t2 [label=\"2. resetVec(zero_y)\"];\n"
        "  t3 [label=\"3. resetVec(g_psi2)\"];\n"
        "  t4 [label=\"4. psi2.addForce(f: g_psi2, x: y, v: zero_y)\", style=bold];\n"
        "  t5 [label=\"5. vOp(g_psi2 = -g_psi2)\"];\n"
        "  t6 [label=\"6. phi.applyJ(out: v_y, in: v)\", style=bold];\n"
        "  t7 [label=\"7. resetVec(c1)\"];\n"
        "  t8 [label=\"8. psi2.addDForce(df: c1, dx: v_y, x: y, v: zero_y, kFactor: -1, bFactor: 0)\", style=bold];\n"
        "  t9 [label=\"9. phi.updateK(childForce: g_psi2)\", style=bold];\n"
        "  t10 [label=\"10. resetVec(g_psi1)\"];\n"
        "  t11 [label=\"11. resetVec(zero_x)\"];\n"
        "  t12 [label=\"12. psi1.addForce(f: g_psi1, x: x, v: zero_x)\", style=bold];\n"
        "  t13 [label=\"13. resetVec(f)\"];\n"
        "  t14 [label=\"14. phi.applyJT(out: f, in: c1)\", style=bold];\n"
        "  t15 [label=\"15. phi.applyDJT(out: f, childForce: g_psi2, dx: v, kFactor: 1)\", style=bold];\n"
        "  t16 [label=\"16. psi1.addDForce(df: f, dx: v, x: x, v: zero_x, kFactor: -1, bFactor: 0)\", style=bold];\n"
        "  t1 -> t4;\n"
        "  t2 -> t4;\n"
        "  t3 -> t4;\n"
        "  t4 -> t5;\n"
        "  t1 -> t6;\n"
        "  t4 -> t8;\n"
        "  t6 -> t8;\n"
        "  t7 -> t8;\n"
        "  t5 -> t9;\n"
        "  t6 -> t9;\n"
        "  t10 -> t12;\n"
        "  t11 -> t12;\n"
        "  t8 -> t14;\n"
        "  t9 -> t14;\n"
        "  t13 -> t14;\n"
        "  t14 -> t15;\n"
        "  t12 -> t16;\n"
        "  t15 -> t16;\n"
        "}\n");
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

TEST_F(ExpressionTest, OneRunCallsAddForceOnceForTheValueAndTheLinearization)
{
    expr::Context ctx(mappingGraph);
    const auto x = ctx.point();
    const auto g = expr::grad(ctx.potential(x), x);
    const auto H = expr::grad(g, x);
    const auto Hv = H(ctx.tangent("v"));

    // hess psi1(x) needs psi1 linearized at x: the call of addForce computing g does it
    expr::Program program(ctx);
    program.run({ expr::evaluate(expr::squaredNorm(g)), expr::evaluate(expr::squaredNorm(Hv)) });
    EXPECT_EQ(forceX->nbAddForce, 1);
    EXPECT_NEAR(std::sqrt(program.value(expr::squaredNorm(Hv))),
                std::abs((a + b * 4 * x0 * x0 + b * (x0 * x0 - q) * 2) * r0), 1e-12);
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
