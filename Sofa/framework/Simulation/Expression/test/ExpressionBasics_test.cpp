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
#include <sofa/component/statecontainer/MechanicalObject.h>
#include <sofa/core/MechanicalParams.h>
#include <sofa/core/behavior/ForceField.h>
#include <sofa/core/behavior/Mass.h>
#include <sofa/core/behavior/ProjectiveConstraintSet.h>
#include <sofa/defaulttype/VecTypes.h>
#include <sofa/simulation/MappingGraph.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>
#include <sofa/simulation/expression/Expressions.h>

/**
 * Small tests of the expression library, one concept per test, on the simplest scene:
 *
 *   X: one state with 2 dofs (1D), no mapping
 *   - psi(x; r) = sum_i 1/2 a (x_i - p)^2,   generalized gradient g = a (x - p) + d r
 *   - metric (mass): M = m I
 *   - projection: the dof 0 is fixed
 *
 * They are meant to be read as examples. See README.md in sofa/simulation/expression.
 */
namespace sofa
{

namespace
{

using DataTypes = defaulttype::Vec1Types;
using Coord = DataTypes::Coord;
using Deriv = DataTypes::Deriv;
using MechanicalObject1D = component::statecontainer::MechanicalObject<DataTypes>;
namespace expression = simulation::expression;

/// psi(x; r) = sum_i 1/2 a (x_i - p)^2 ; SOFA computes f = -g = -(a (x - p) + d r)
class Quadratic : public core::behavior::ForceField<DataTypes>
{
public:
    SOFA_CLASS(Quadratic, SOFA_TEMPLATE(core::behavior::ForceField, DataTypes));
    SReal a { 1 }, p { 0 }, d { 0 };

    void addForce(const core::MechanicalParams*, DataVecDeriv& f, const DataVecCoord& x, const DataVecDeriv& v) override
    {
        auto F = helper::getWriteAccessor(f);
        const auto X = helper::getReadAccessor(x);
        const auto V = helper::getReadAccessor(v);
        for (std::size_t i = 0; i < X.size(); ++i)
            F[i][0] -= a * (X[i][0] - p) + (i < V.size() ? d * V[i][0] : 0);
    }
    SReal getPotentialEnergy(const core::MechanicalParams*, const DataVecCoord& x) const override
    {
        SReal e = 0;
        for (const auto& xi : helper::getReadAccessor(x)) e += 0.5 * a * (xi[0] - p) * (xi[0] - p);
        return e;
    }
protected:
    void doAddDForce(const core::MechanicalParams* mparams, const AddDForceVectors& vectors) override
    {
        auto DF = helper::getWriteAccessor(vectors.df);
        const auto DX = helper::getReadAccessor(vectors.dx);
        for (std::size_t i = 0; i < DX.size(); ++i)
            DF[i][0] -= (mparams->kFactor() * a + mparams->bFactor() * d) * DX[i][0];
    }
};

/// M = m I (no gravity)
class ConstantMetric : public core::behavior::Mass<DataTypes>
{
public:
    SOFA_CLASS(ConstantMetric, SOFA_TEMPLATE(core::behavior::Mass, DataTypes));
    SReal m { 1 };

    void addMDx(const core::MechanicalParams*, DataVecDeriv& f, const DataVecDeriv& dx, SReal factor) override
    {
        auto F = helper::getWriteAccessor(f);
        const auto DX = helper::getReadAccessor(dx);
        for (std::size_t i = 0; i < DX.size(); ++i) F[i][0] += factor * m * DX[i][0];
    }
    void addForce(const core::MechanicalParams*, DataVecDeriv&, const DataVecCoord&, const DataVecDeriv&) override {}
    bool isDiagonal() const override { return true; }
    SReal getPotentialEnergy(const core::MechanicalParams*, const DataVecCoord&) const override { return 0; }
protected:
    void doAddDForce(const core::MechanicalParams*, const AddDForceVectors&) override {}
};

/// The dof 0 is fixed: its component of tangents and cotangents is zeroed.
class FixFirstDof : public core::behavior::ProjectiveConstraintSet<DataTypes>
{
public:
    SOFA_CLASS(FixFirstDof, SOFA_TEMPLATE(core::behavior::ProjectiveConstraintSet, DataTypes));

    void projectResponse(const core::MechanicalParams*, DataVecDeriv& dx) override
    {
        helper::getWriteAccessor(dx)[0] = Deriv(0);
    }
    void projectVelocity(const core::MechanicalParams*, DataVecDeriv& v) override
    {
        helper::getWriteAccessor(v)[0] = Deriv(0);
    }
    void projectPosition(const core::MechanicalParams*, DataVecCoord&) override {}
    void projectJacobianMatrix(const core::MechanicalParams*, DataMatrixDeriv&) override {}
};

class ExpressionBasics : public ::testing::Test
{
protected:
    static constexpr SReal a = 3, p = 0.5, d = 0.25, m = 2;
    static constexpr SReal x0[2] = { 2, -1 };   // positions
    static constexpr SReal v0[2] = { 0.5, -0.3 }; // velocities

    simulation::Node::SPtr root;
    MechanicalObject1D::SPtr mo;
    simulation::MappingGraph mappingGraph;
    core::MechanicalParams mparams { *core::ExecParams::defaultInstance() };

    void SetUp() override
    {
        root = simulation::getSimulation()->createNewNode("root");
        mo = core::objectmodel::New<MechanicalObject1D>();
        mo->setName("x");
        mo->resize(2);
        root->addObject(mo);

        auto psi = core::objectmodel::New<Quadratic>();
        psi->setName("psi");
        psi->a = a; psi->p = p; psi->d = d;
        root->addObject(psi);
        auto mass = core::objectmodel::New<ConstantMetric>();
        mass->setName("mass");
        mass->m = m;
        root->addObject(mass);

        root->init(core::ExecParams::defaultInstance());
        mappingGraph.build(root.get());

        mo->vRealloc(&mparams, core::vec_id::write_access::force);
        mo->vRealloc(&mparams, core::vec_id::write_access::dx);
        for (int i = 0; i < 2; ++i)
        {
            (*mo->writePositions())[i] = Coord(x0[i]);
            (*mo->writeVelocities())[i] = Deriv(v0[i]);
        }
    }

    void addProjection()
    {
        root->addObject(core::objectmodel::New<FixFirstDof>());
        root->init(core::ExecParams::defaultInstance());
        mappingGraph.build(root.get());
    }

    SReal read(core::ConstVecId id, int i) const
    {
        if (id.type == core::V_COORD)
            return helper::getReadAccessor(*mo->read(core::ConstVecCoordId(id)))[i][0];
        return helper::getReadAccessor(*mo->read(core::ConstVecDerivId(id)))[i][0];
    }
    SReal force(int i) const { return read(core::vec_id::read_access::force, i); }
    SReal position(int i) const { return read(core::vec_id::read_access::position, i); }

    static SReal energyAt(SReal x_0, SReal x_1)
    {
        return 0.5 * a * ((x_0 - p) * (x_0 - p) + (x_1 - p) * (x_1 - p));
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

/*************************************************************************************
 * Expressions are symbolic: building them evaluates nothing
 *************************************************************************************/

TEST_F(ExpressionBasics, BuildingExpressionsEvaluatesNothing)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto E = context.potential(x);
    const auto g = expression::gradient(E, x);
    const auto H = expression::gradient(g, x);

    expression::Program program(context);
    EXPECT_EQ(program.numberOfComponentCalls(), 0u); // no component was called yet

    program.evaluate(E);
    EXPECT_GT(program.numberOfComponentCalls(), 0u); // now they were
}

TEST_F(ExpressionBasics, EachExpressionHasASpace)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto E = context.potential(x);
    const auto g = expression::gradient(E, x);
    const auto H = expression::gradient(g, x);

    EXPECT_EQ(x.space(), expression::Space::Point);
    EXPECT_EQ(v.space(), expression::Space::Tangent);
    EXPECT_EQ(E.node()->space, expression::Space::Scalar);
    EXPECT_EQ(expression::squaredNorm(g).node()->space, expression::Space::Scalar);
    EXPECT_EQ(g.space(), expression::Space::Cotangent);      // a gradient is a linear form on tangents
    EXPECT_EQ(H(v).space(), expression::Space::Cotangent);   // the Hessian maps tangents to cotangents
    EXPECT_EQ(expression::retract(x, v).space(), expression::Space::Point);
}

TEST_F(ExpressionBasics, IdenticalExpressionsAreTheSameNode)
{
    // Nodes are hash-consed: building the same thing twice gives the same node. This is what
    // lets a derivative share the evaluation of the function it derives.
    expression::Context context(mappingGraph);
    const auto x = context.point("x");
    EXPECT_EQ(context.point("x").node(), x.node());          // variables are identified by name
    EXPECT_NE(context.point("other").node(), x.node());

    const auto g1 = expression::gradient(context.potential(x), x);
    const auto g2 = expression::gradient(context.potential(x), x);
    EXPECT_EQ(g1.node(), g2.node());
}

TEST_F(ExpressionBasics, BuildersSimplifyTrivialExpressions)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto g = expression::gradient(context.potential(x), x);

    EXPECT_EQ((1 * g).node(), g.node());                   // scale by 1 is the identity
    EXPECT_EQ((2 * (3 * g)).node(), (6 * g).node());       // nested scales are merged
    EXPECT_TRUE((0 * g).node()->isZero());                 // scale by 0 is zero
    EXPECT_EQ((g + 0 * g).node(), g.node());               // zero terms are dropped
}

/*************************************************************************************
 * Evaluation: the Program calls the components
 *************************************************************************************/

TEST_F(ExpressionBasics, EvaluateTheEnergy)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();          // bound to vec_id::position
    const auto E = context.potential(x);

    expression::Program program(context);
    EXPECT_NEAR(program.evaluate(E), energyAt(x0[0], x0[1]), 1e-12);
}

TEST_F(ExpressionBasics, AssignTheGradientToTheForceVector)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto f = context.cotangent("f");   // bound to vec_id::force
    const auto g = expression::gradient(context.potential(x), x);

    expression::Program program(context);
    program.assign(f, -g);               // forces are the opposite of the gradient

    for (int i = 0; i < 2; ++i)
        EXPECT_NEAR(force(i), -a * (x0[i] - p), 1e-12);
}

TEST_F(ExpressionBasics, ApplyTheHessianMatrixFree)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto H = expression::gradient(expression::gradient(context.potential(x), x), x); // lazy operator

    expression::Program program(context);
    auto dx = mo->writeOnlyDx();
    (*dx)[0] = Deriv(1); (*dx)[1] = Deriv(-2);
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);

    EXPECT_NEAR(force(0), a * 1, 1e-12);
    EXPECT_NEAR(force(1), a * -2, 1e-12);
}

TEST_F(ExpressionBasics, SquaredNormOfAField)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto g = expression::gradient(context.potential(x), x);

    expression::Program program(context);
    const SReal g0 = a * (x0[0] - p), g1 = a * (x0[1] - p);
    EXPECT_NEAR(program.squaredNorm(g), g0 * g0 + g1 * g1, 1e-12);
}

/*************************************************************************************
 * Variables and assignments
 *************************************************************************************/

TEST_F(ExpressionBasics, AssignToABoundVariableWritesTheScene)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();          // vec_id::position
    const auto v = context.tangent();        // vec_id::velocity

    expression::Program program(context);
    program.assign(x, expression::retract(x, v)); // x <- x + v

    for (int i = 0; i < 2; ++i)
        EXPECT_NEAR(position(i), x0[i] + v0[i], 1e-12);
}

TEST_F(ExpressionBasics, AnOwnedVariableIsACopy)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto saved = context.newPoint("saved"); // storage owned by the Program

    expression::Program program(context);
    program.assign(saved, x);                 // copy of the current positions
    program.assign(x, expression::retract(x, v));   // the scene moves...
    for (int i = 0; i < 2; ++i)
        EXPECT_NEAR(position(i), x0[i] + v0[i], 1e-12);

    // ... the copy does not
    EXPECT_NEAR(program.evaluate(context.potential(saved)), energyAt(x0[0], x0[1]), 1e-12);
    EXPECT_NEAR(program.evaluate(context.potential(x)), energyAt(x0[0] + v0[0], x0[1] + v0[1]), 1e-12);
}

TEST_F(ExpressionBasics, AnOwnedVariableStartsAtZero)
{
    expression::Context context(mappingGraph);
    const auto t = context.newTangent("t");

    expression::Program program(context);
    EXPECT_EQ(program.squaredNorm(t), 0);
}

/*************************************************************************************
 * Plans: what is computed, and when
 *************************************************************************************/

TEST_F(ExpressionBasics, StatementsRunTogetherComputeEachValueOnce)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto f = context.cotangent("f");
    const auto g = expression::gradient(context.potential(x), x);

    expression::Program program(context);
    program.assign(f, -g);
    const auto callsForOne = program.numberOfComponentCalls(); // addForce of psi and of the mass

    // g is used by both statements: in one run, it is computed once
    const auto start = program.numberOfComponentCalls();
    program.run({ expression::assign(f, -g), expression::evaluate(expression::squaredNorm(g)) });
    EXPECT_EQ(program.numberOfComponentCalls() - start, callsForOne);

    const SReal g0 = a * (x0[0] - p), g1 = a * (x0[1] - p);
    EXPECT_NEAR(program.value(expression::squaredNorm(g)), g0 * g0 + g1 * g1, 1e-12);
    EXPECT_NEAR(force(0), -g0, 1e-12);
}

TEST_F(ExpressionBasics, AValueIsComputedAgainAfterAnAssignmentOfItsInputs)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto E = context.potential(x);

    expression::Program program(context);
    program.run({ expression::evaluate(E), expression::assign(x, expression::retract(x, v)), expression::evaluate(E + E) });
    EXPECT_NEAR(program.value(E), energyAt(x0[0], x0[1]), 1e-12);
    EXPECT_NEAR(program.value(E + E), 2 * energyAt(x0[0] + v0[0], x0[1] + v0[1]), 1e-12);
}

TEST_F(ExpressionBasics, PlansAreCompiledOnceAndKeepTheirVectors)
{
    // number of tangent/cotangent vectors allocated in the state
    const auto nbVectors = [this]
    {
        core::VecDerivId id(core::VecDerivId::V_FIRST_DYNAMIC_INDEX);
        mo->vAvail(core::ExecParams::defaultInstance(), id);
        return id.index;
    };
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto f = context.cotangent("f");
    const auto g = expression::gradient(context.potential(x), x);

    expression::Program program(context);
    const expression::Statements statements { expression::assign(f, -g) };
    EXPECT_EQ(&program.plan(statements), &program.plan(statements));

    program.run(statements);
    const auto allocated = nbVectors();
    program.run(statements); // e.g. at the next time step
    EXPECT_EQ(nbVectors(), allocated);

    // the temporaries are shared with the other plans
    program.run({ expression::assign(f, g) });
    EXPECT_EQ(nbVectors(), allocated);
}

TEST_F(ExpressionBasics, ApplyingAnOperatorAgainReusesItsLinearization)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto H = expression::gradient(expression::gradient(context.potential(x), x), x);

    expression::Program program(context);
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    const auto first = program.numberOfComponentCalls();
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    const auto second = program.numberOfComponentCalls() - first;
    EXPECT_LT(second, first); // addForce (the linearization) is not called again

    // ... until the point changes
    program.assign(x, expression::retract(x, v));
    const auto start = program.numberOfComponentCalls();
    program.apply(H, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_GT(program.numberOfComponentCalls() - start, second);
}

TEST_F(ExpressionBasics, ALinearizationCanBeDoneWithOtherStatements)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto f = context.cotangent("f");
    const auto g = expression::gradient(context.potential(x), x);
    const auto H = expression::gradient(g, x);

    // the forces are computed for f, and they linearize the components for H at the same time
    expression::Program program(context);
    program.run({ expression::assign(f, -g), expression::linearize(H) });
    const auto calls = program.numberOfComponentCalls();
    program.linearize(H); // already done
    EXPECT_EQ(program.numberOfComponentCalls(), calls);
}

/*************************************************************************************
 * Differentiation
 *************************************************************************************/

TEST_F(ExpressionBasics, DerivativeWithRespectToTheRate)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto f = context.cotangent("f");
    const auto g = expression::gradient(context.potential(x, v), x);  // a (x - p) + d v
    const auto B = expression::gradient(g, v);                     // d I

    expression::Program program(context);
    program.assign(f, g);
    for (int i = 0; i < 2; ++i)
        EXPECT_NEAR(force(i), a * (x0[i] - p) + d * v0[i], 1e-12);

    program.assign(f, B(v));                             // operators apply to symbolic fields
    for (int i = 0; i < 2; ++i)
        EXPECT_NEAR(force(i), d * v0[i], 1e-12);
}

TEST_F(ExpressionBasics, LinearCombinationOfOperators)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto f = context.cotangent("f");
    const auto H = expression::gradient(expression::gradient(context.potential(x), x), x); // a I
    const auto M = context.metric(x);                                  // m I

    expression::Program program(context);
    program.assign(f, (2 * H + 3 * M)(v));
    for (int i = 0; i < 2; ++i)
        EXPECT_NEAR(force(i), (2 * a + 3 * m) * v0[i], 1e-12);
}

TEST_F(ExpressionBasics, TheMetric)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto f = context.cotangent("f");
    const auto M = context.metric(x);

    expression::Program program(context);
    program.assign(f, M(v));                             // momentum M v
    for (int i = 0; i < 2; ++i)
        EXPECT_NEAR(force(i), m * v0[i], 1e-12);
}

TEST_F(ExpressionBasics, ChainRuleThroughASubstitution)
{
    // E(x(v)) with x(v) = x0 + h v:  dE/dv = h g(x(v))
    constexpr SReal h = 0.1;
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto f = context.cotangent("f");
    const auto start = context.newPoint("start");

    const auto xOfV = expression::retract(start, h * v);
    const auto Ev = expression::substitute(context.potential(x), x, xOfV);   // a function of v only
    const auto dEdv = expression::gradient(Ev, v);

    expression::Program program(context);
    program.assign(start, x);
    program.assign(f, dEdv);
    for (int i = 0; i < 2; ++i)
        EXPECT_NEAR(force(i), h * a * (x0[i] + h * v0[i] - p), 1e-12);
}

TEST_F(ExpressionBasics, ForwardAndReverseModesAgree)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto g = expression::gradient(context.potential(x), x);

    // jacobianVectorProduct: (dg/dx) v (forward sweep) ; vectorJacobianProduct: v^T (dg/dx) (reverse sweep). Equal: H is symmetric.
    const auto forward = expression::jacobianVectorProduct(g, x, v);
    const auto reverse = expression::vectorJacobianProduct(g, x, v);
    const auto transposed = expression::transpose(expression::gradient(g, x))(v);

    expression::Program program(context);
    EXPECT_NEAR(program.squaredNorm(forward - reverse), 0, 1e-24);
    EXPECT_NEAR(program.squaredNorm(forward - transposed), 0, 1e-24);
    EXPECT_NEAR(program.squaredNorm(forward), a * a * (v0[0] * v0[0] + v0[1] * v0[1]), 1e-12);
}

TEST_F(ExpressionBasics, AMissingRuleThrowsUnlessNeglected)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto H = expression::gradient(expression::gradient(context.potential(x), x), x);

    // d(H v)/dx is a third derivative: the components do not provide it
    EXPECT_THROW(expression::gradient(H(v), x), expression::MissingRuleError);

    // the caller can accept to neglect it, and gets the list of what was dropped
    sofa::type::vector<std::string> neglected;
    const auto T = expression::gradient(H(v), x, { expression::MissingRulePolicy::Neglect, &neglected });
    EXPECT_TRUE(T.isZero());
    EXPECT_FALSE(neglected.empty());
}

/*************************************************************************************
 * Projection
 *************************************************************************************/

TEST_F(ExpressionBasics, ProjectionRemovesTheFixedDirections)
{
    addProjection();
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto f = context.cotangent("f");
    const auto g = expression::gradient(context.potential(x), x);

    expression::Program program(context);
    program.assign(f, context.project(g));
    EXPECT_NEAR(force(0), 0, 1e-12);                     // fixed dof
    EXPECT_NEAR(force(1), a * (x0[1] - p), 1e-12);
}

/*************************************************************************************
 * Inspection
 *************************************************************************************/

TEST_F(ExpressionBasics, TwoWaysToPrintAnExpression)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto f = context.cotangent("f");
    const auto g = expression::gradient(context.potential(x), x);

    // 1. formula: what is computed
    EXPECT_EQ(expression::formula(g, "g"), "g = grad mass(x) + grad psi(x)\n");

    // 2. plan: how it is computed, i.e. the operations which are executed. Both forces are
    //    added directly into f, since f = -g is the sum of the forces.
    expression::Program program(context);
    EXPECT_EQ(expression::toString(program.plan({ expression::assign(f, -g) })),
        "f <- -(grad mass(x) + grad psi(x))\n"
        "    1. resetVec(zero_x)\n"
        "    2. resetVec(f)\n"
        "    3. mass.addForce(f: f, x: x, v: zero_x)\n"
        "    4. psi.addForce(f: f, x: x, v: zero_x)\n"
        "  where\n"
        "    zero_x = 0\n"
        "  4 tasks, 2 component calls, 1 temporary vector (x: 1)\n");
}

TEST_F(ExpressionBasics, TasksAddingIntoTheSameVector)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto f = context.cotangent("f");
    const auto g = expression::gradient(context.potential(x), x);

    expression::Program program(context);
    const auto& plan = program.plan({ expression::assign(f, -g) });

    // both forces are added into f: the second addition waits for the first one, so that the
    // sum is computed in the same order as on one thread
    const int massForce = positionOfTask(plan, expression::Task::Action::AddForce, "mass");
    const int springForce = positionOfTask(plan, expression::Task::Action::AddForce, "psi");
    ASSERT_GE(massForce, 0);
    ASSERT_GE(springForce, 0);
    EXPECT_EQ(plan.tasks[massForce].output, plan.tasks[springForce].output);
    EXPECT_TRUE(waitsFor(plan, springForce, massForce));
}

TEST_F(ExpressionBasics, TasksOfVariablesSharingAVector)
{
    expression::Context context(mappingGraph);
    const auto velocity = context.tangent("velocity");
    const auto v = context.tangent("v");  // bound to the same vector of the scene as velocity
    const auto v0 = context.newTangent("v0");
    const auto w = context.newTangent("w");

    expression::Program program(context);
    const auto& plan = program.plan({ expression::assign(v0, velocity), expression::assign(v, 2 * w) });

    // v0 <- velocity, then v <- 2 w: two copies, and v is pushed to the mapped states
    ASSERT_EQ(plan.tasks.size(), 3u);
    EXPECT_EQ(plan.tasks[0].action, expression::Task::Action::CombineVectors);
    EXPECT_EQ(plan.tasks[1].action, expression::Task::Action::CombineVectors);
    EXPECT_EQ(plan.tasks[2].action, expression::Task::Action::PropagateToMappedStates);

    // v is the vector of velocity: writing it waits for the copy of velocity into v0
    EXPECT_TRUE(waitsFor(plan, 1, 0));
    EXPECT_TRUE(waitsFor(plan, 2, 1));
}

TEST_F(ExpressionBasics, FormulaOfABackwardEulerStep)
{
    // The residual of a backward Euler step and the Newton operator derived from it
    constexpr SReal h = 0.01;
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent("v");
    const auto x0 = context.newPoint("x0");
    const auto v0 = context.newTangent("v0");
    const auto g = expression::gradient(context.potential(x, v), x);
    const auto M = context.metric(x);
    const auto R = expression::substitute((1 / h) * M(v - v0) + g, x, expression::retract(x0, h * v));
    const auto A = expression::gradient(R, v, { expression::MissingRulePolicy::Neglect, nullptr });

    EXPECT_EQ(expression::formula(R, "R"),
        "R = grad mass(p1; v) + grad psi(p1; v) + 100*M_mass(p1) (v - v0)\n"
        "  where\n"
        "    p1 = x0 (+) 0.01*v\n");
    // the two derivatives of the gradient of each force field are collected: one call of
    // addDForce, with kFactor and bFactor, as in SOFA
    EXPECT_EQ(expression::formula(A, "A"),
        "A(dv) = (0.01*hess + d_r grad) mass(p1; v) dv + (0.01*hess + d_r grad) psi(p1; v) dv + 100*M_mass(p1) dv\n"
        "  where\n"
        "    p1 = x0 (+) 0.01*v\n");
}

TEST_F(ExpressionBasics, LikeTermsAreCollected)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent();
    const auto dv = context.tangent("dv");
    const auto g = expression::gradient(context.potential(x, v), x);
    const auto H = expression::gradient(g, x);
    const auto B = expression::gradient(g, v);
    const auto M = context.metric(x);

    // same term: a n + b n = (a + b) n
    EXPECT_EQ(expression::formula(0.5 * M(dv) + M(dv), "u"), "u = 1.5*M_mass(x) dv\n");
    EXPECT_EQ(expression::formula(M(dv) - M(dv), "u"), "u = 0\n");

    // derivatives of the same gradient in the same direction: one call of addDForce
    EXPECT_EQ(expression::formula(0.1 * H(dv) + B(dv) + 0.02 * H(dv), "u"),
        "u = (0.12*hess + d_r grad) mass(x; r) dv + (0.12*hess + d_r grad) psi(x; r) dv\n");

    // a nested sum with a term in common is expanded (here, as far as needed), otherwise it is kept
    EXPECT_EQ(expression::formula(0.1 * (H(dv) + M(dv)) + M(dv), "u"),
        "u = 0.1*(hess mass(x; r) dv + hess psi(x; r) dv) + 1.1*M_mass(x) dv\n");
    EXPECT_EQ(expression::formula(0.1 * (H(dv) + M(dv)) + B(v), "u"),
        "u = 0.1*(M_mass(x) dv + hess mass(x; r) dv + hess psi(x; r) dv) + d_r grad mass(x; r) r + d_r grad psi(x; r) r\n");

    // fewer calls: the operator of a backward Euler step with Rayleigh damping calls each component once
    const auto A = 100 * M + 0.1 * M + B + 0.01 * H + 0.1 * H;
    expression::Program program(context);
    program.apply(A, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    const auto calls = program.numberOfComponentCalls();
    program.apply(A, core::vec_id::write_access::dx, core::vec_id::write_access::force);
    EXPECT_EQ(program.numberOfComponentCalls() - calls, 3u); // addMDx, and addDForce of mass and psi
}

/*************************************************************************************
 * Dot product: a cotangent applied to a tangent
 *************************************************************************************/

TEST_F(ExpressionBasics, DotPairsACotangentAndATangent)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent("v");
    const auto g = expression::gradient(context.potential(x), x);

    // the work of g along v: sum_i g_i v_i
    expression::Program program(context);
    const SReal expected = a * (x0[0] - p) * v0[0] + a * (x0[1] - p) * v0[1];
    EXPECT_NEAR(program.evaluate(expression::dot(g, v)), expected, 1e-12);
    EXPECT_NEAR(program.evaluate(expression::dot(v, g)), expected, 1e-12); // the order does not matter
    EXPECT_EQ(expression::formula(expression::dot(g, 2 * v), "w"), "w = 2*<grad mass(x) + grad psi(x), v>\n");

    // two tangents (or two cotangents) cannot be paired without a metric
    EXPECT_THROW(expression::dot(v, v), std::invalid_argument);
    EXPECT_THROW(expression::dot(g, g), std::invalid_argument);
}

TEST_F(ExpressionBasics, DerivativesOfADotProduct)
{
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent("v");
    const auto f = context.cotangent("f");
    const auto E = context.potential(x);
    const auto g = expression::gradient(E, x);

    expression::Program program(context);

    // reverse mode: grad <g(x), v> = H v, a Hessian-vector product (H = a I)
    program.assign(f, expression::gradient(expression::dot(g, v), x));
    for (int i = 0; i < 2; ++i) EXPECT_NEAR(force(i), a * v0[i], 1e-12);

    // a quadratic form: grad 1/2 <M v, v> = M v
    program.assign(f, expression::gradient(0.5 * expression::dot(context.metric(x)(v), v), v));
    for (int i = 0; i < 2; ++i) EXPECT_NEAR(force(i), m * v0[i], 1e-12);
}

TEST_F(ExpressionBasics, GradientOfAnIncrementalPotential)
{
    // Backward Euler as a minimization: Phi(v) = 1/2 <M (v - v0), v - v0> + E(x0 (+) h v).
    // Its gradient is h R(v), with R the residual of backward Euler, and its Hessian M + h^2 H.
    constexpr SReal h = 0.1;
    expression::Context context(mappingGraph);
    const auto x = context.point();
    const auto v = context.tangent("v");
    const auto x0v = context.newPoint("x0");
    const auto v0v = context.newTangent("v0");
    const auto f = context.cotangent("f");
    const auto M = context.metric(x);
    const auto Phi = expression::substitute(0.5 * expression::dot(M(v - v0v), v - v0v) + context.potential(x), x,
                                      expression::retract(x0v, h * v));
    const expression::DifferentiationOptions neglect { expression::MissingRulePolicy::Neglect, nullptr }; // dM/dx
    const auto G = expression::gradient(Phi, v, neglect);
    const auto A = expression::gradient(G, v, neglect);

    EXPECT_EQ(expression::formula(G, "G"),
        "G = M_mass(p1) (v - v0) + 0.1*(grad mass(p1) + grad psi(p1))\n"
        "  where\n"
        "    p1 = x0 (+) 0.1*v\n");
    EXPECT_EQ(expression::formula(A, "A"),            // symmetric by construction
        "A(dv) = M_mass(p1) dv + 0.01*(hess mass(p1) dv + hess psi(p1) dv)\n"
        "  where\n"
        "    p1 = x0 (+) 0.1*v\n");

    // with x0 = 0 and v0 = 0 (owned variables, not assigned): G = M v + h g(h v)
    expression::Program program(context);
    program.run({ expression::assign(f, G) });
    for (int i = 0; i < 2; ++i) EXPECT_NEAR(force(i), m * v0[i] + h * a * (h * v0[i] - p), 1e-12);
}

}  // namespace

}  // namespace sofa
