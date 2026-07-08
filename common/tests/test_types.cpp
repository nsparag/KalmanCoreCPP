// ============================================================
// KalmanCoreCPP
// ------------------------------------------------------------
// File     : test_types.cpp
// Purpose  : Sanity checks for common type aliases.
// ============================================================

#include <kalmancore/Types.hpp>

#include <gtest/gtest.h>

TEST(CommonTypes, MatrixAliasWorks)
{
    kalmancore::Matrix m = kalmancore::Matrix::Identity(3, 3);

    EXPECT_EQ(m.rows(), 3);
    EXPECT_EQ(m.cols(), 3);
    EXPECT_DOUBLE_EQ(m(0, 0), 1.0);
    EXPECT_DOUBLE_EQ(m(0, 1), 0.0);
}

TEST(CommonTypes, VectorAliasWorks)
{
    kalmancore::Vector v = kalmancore::Vector::Zero(4);

    EXPECT_EQ(v.size(), 4);
    EXPECT_DOUBLE_EQ(v(0), 0.0);
    EXPECT_DOUBLE_EQ(v(3), 0.0);
}

TEST(CommonTypes, MatrixVectorProductHasExpectedShape)
{
    kalmancore::Matrix A = kalmancore::Matrix::Identity(2, 2);
    kalmancore::Vector x(2);
    x << 3.0, 4.0;

    kalmancore::Vector y = A * x;

    EXPECT_EQ(y.size(), 2);
    EXPECT_DOUBLE_EQ(y(0), 3.0);
    EXPECT_DOUBLE_EQ(y(1), 4.0);
}