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
#include <sofa/helper/decompose.h>

namespace sofa
{

using sofa::type::Mat;
using sofa::type::Vec;

/// Checks that U and V are rotations, and that F = U S V^T
template <sofa::Size N>
void checkStableSVD(const Mat<N, N, SReal>& F)
{
    using Matrix = Mat<N, N, SReal>;

    Matrix U, V;
    Vec<N, SReal> S;
    EXPECT_TRUE(helper::Decompose<SReal>::SVD_stable(F, U, S, V));

    const Matrix UtU = U.multTranspose(U);
    const Matrix VtV = V.multTranspose(V);
    const Matrix USVt = U.multDiagonal(S).multTransposed(V);
    for (sofa::Size i = 0; i < N; ++i)
    {
        for (sofa::Size j = 0; j < N; ++j)
        {
            EXPECT_NEAR(UtU(i, j), i == j ? 1 : 0, 1e-10) << i << ", " << j;
            EXPECT_NEAR(VtV(i, j), i == j ? 1 : 0, 1e-10) << i << ", " << j;
            EXPECT_NEAR(USVt(i, j), F(i, j), 1e-10) << i << ", " << j;
        }
    }
    EXPECT_NEAR(determinant(U), 1, 1e-10);
    EXPECT_NEAR(determinant(V), 1, 1e-10);
}

/// The matrix is a dyadic product: it collapses the space to a line.
TEST(Decompose, stableSVDRank1Matrix3x3)
{
    const Vec<3, SReal> restDirection = Vec<3, SReal>(1, -2, 0.5).normalized();
    for (const auto& direction : {Vec<3, SReal>(1, 0, 0), Vec<3, SReal>(0, 1, 0), Vec<3, SReal>(0, 0, 1),
                                  Vec<3, SReal>(1, 1, 0), Vec<3, SReal>(-1, 2, 3), Vec<3, SReal>(3, 2, -1)})
    {
        checkStableSVD<3>(sofa::type::dyad(direction, direction));
        checkStableSVD<3>(sofa::type::dyad(direction, restDirection));
    }
}

TEST(Decompose, stableSVDRank1Matrix2x2)
{
    const Vec<2, SReal> restDirection = Vec<2, SReal>(1, -2).normalized();
    for (const auto& direction : {Vec<2, SReal>(1, 0), Vec<2, SReal>(0, 1), Vec<2, SReal>(1, 1), Vec<2, SReal>(-1, 3)})
    {
        checkStableSVD<2>(sofa::type::dyad(direction, direction));
        checkStableSVD<2>(sofa::type::dyad(direction, restDirection));
    }
}

}
