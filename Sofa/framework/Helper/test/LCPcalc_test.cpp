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
#include <sofa/helper/LCPcalc.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{

/// Constraint problem with a dense, symmetric and positive-definite compliance matrix
struct LCPProblem
{
    explicit LCPProblem(const int dimension)
        : dim(dimension), values(dimension * dimension), rows(dimension), dfree(dimension)
    {
        for (int i = 0; i < dim; ++i)
        {
            rows[i] = values.data() + i * dim;
            for (int j = 0; j < dim; ++j)
            {
                rows[i][j] = (i == j ? 2_sreal : 0_sreal) + std::cos(static_cast<SReal>(i - j)) / dim;
            }
            // both signs, so that some of the constraints are active, and others are not
            dfree[i] = std::sin(static_cast<SReal>(2 * i + 4));
        }
    }

    /// dfree + W * force
    std::vector<SReal> violation(const std::vector<SReal>& force) const
    {
        std::vector<SReal> d = dfree;
        for (int i = 0; i < dim; ++i)
        {
            for (int j = 0; j < dim; ++j)
            {
                d[i] += rows[i][j] * force[j];
            }
        }
        return d;
    }

    int dim;
    std::vector<SReal> values;
    std::vector<SReal*> rows;
    std::vector<SReal> dfree;
};

constexpr SReal tolerance = 1e-12_sreal;
constexpr SReal epsilon = 1e-9_sreal;
constexpr int maxIterations = 1000;

void checkFrictionContacts(const LCPProblem& problem, const std::vector<SReal>& force, const SReal mu)
{
    const std::vector<SReal> d = problem.violation(force);

    int nbActive = 0;
    for (int i = 0; i < problem.dim; i += 3)
    {
        EXPECT_GE(force[i], 0_sreal) << "contact " << i / 3;
        EXPECT_GE(d[i], -epsilon) << "contact " << i / 3;
        EXPECT_NEAR(force[i] * d[i], 0_sreal, epsilon) << "contact " << i / 3;
        EXPECT_LE(std::hypot(force[i + 1], force[i + 2]), mu * force[i] + epsilon) << "contact " << i / 3;
        nbActive += force[i] > 0_sreal;
    }
    EXPECT_GT(nbActive, 0);
}

}

// The dimensions cover sizes which are multiple of the size of the SIMD registers, or not
class LCPcalc_test : public ::testing::TestWithParam<int> {};

TEST_P(LCPcalc_test, gaussSeidelLCP1)
{
    LCPProblem problem(GetParam());

    // the second half is the initial guess of the force. In output, the first half is the force
    std::vector<SReal> result(2 * problem.dim, 0_sreal);
    sofa::helper::gaussSeidelLCP1(problem.dim, problem.dfree.data(), problem.rows.data(),
                                  result.data(), tolerance, maxIterations);
    const std::vector<SReal> force(result.begin(), result.begin() + problem.dim);

    const std::vector<SReal> d = problem.violation(force);
    for (int i = 0; i < problem.dim; ++i)
    {
        EXPECT_GE(force[i], 0_sreal) << "constraint " << i;
        EXPECT_GE(d[i], -epsilon) << "constraint " << i;
        EXPECT_NEAR(force[i] * d[i], 0_sreal, epsilon) << "constraint " << i;
    }
    EXPECT_GT(*std::max_element(force.begin(), force.end()), 0_sreal);
}

TEST_P(LCPcalc_test, nlcp_gaussseidel)
{
    constexpr SReal mu = 0.4_sreal;
    LCPProblem problem(GetParam());

    std::vector<SReal> force(problem.dim, 0_sreal);
    std::vector<SReal> residuals, violations;
    const int converged = sofa::helper::nlcp_gaussseidel(problem.dim, problem.dfree.data(), problem.rows.data(),
        force.data(), mu, tolerance, maxIterations, false, false, 0_sreal, 0_sreal, &residuals, &violations);

    EXPECT_EQ(converged, 1);
    checkFrictionContacts(problem, force, mu);
    ASSERT_FALSE(violations.empty());
    EXPECT_EQ(residuals.size(), violations.size());
    EXPECT_NEAR(violations.back(), 0_sreal, epsilon);
}

TEST_P(LCPcalc_test, nlcp_gaussseidel_violations)
{
    constexpr SReal mu = 0.4_sreal;
    LCPProblem problem(GetParam());

    // a single iteration: not converged
    std::vector<SReal> force(problem.dim, 0_sreal);
    std::vector<SReal> violations;
    sofa::helper::nlcp_gaussseidel(problem.dim, problem.dfree.data(), problem.rows.data(),
        force.data(), mu, 0_sreal, 1, false, false, 0_sreal, 0_sreal, nullptr, &violations);

    const std::vector<SReal> d = problem.violation(force);
    SReal expected = 0;
    for (int i = 0; i < problem.dim; i += 3)
    {
        expected += std::max(-d[i], 0_sreal);
    }
    ASSERT_EQ(violations.size(), 1u);
    EXPECT_NEAR(violations[0], expected, epsilon);
}

TEST_P(LCPcalc_test, nlcp_gaussseidelTimed)
{
    constexpr SReal mu = 0.4_sreal;
    constexpr SReal timeout = 60_sreal;
    LCPProblem problem(GetParam());

    std::vector<SReal> force(problem.dim, 0_sreal);
    const int converged = sofa::helper::nlcp_gaussseidelTimed(problem.dim, problem.dfree.data(), problem.rows.data(),
        force.data(), mu, tolerance, maxIterations, false, timeout);

    EXPECT_EQ(converged, 1);
    checkFrictionContacts(problem, force, mu);
}

INSTANTIATE_TEST_SUITE_P(dimensions, LCPcalc_test, ::testing::Values(3, 6, 9, 24, 63));
