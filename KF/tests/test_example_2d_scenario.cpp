// ============================================================
// KalmanCoreCPP
// ------------------------------------------------------------
// File     : test_example_2d_scenario.cpp
// Purpose  : Scenario-level tests mirroring example_2d.cpp.
//
// Recreates the same 2D constant-velocity filter and simulation
// loop used in the 2D example and verifies convergence, RMSE
// improvement, covariance shrinkage, and reproducibility.
// ============================================================

#include <kalmancore/KalmanFilter.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

namespace kc = kalmancore;

// ============================================================
// Scenario parameters
// ============================================================

namespace
{

struct Scenario
{
    double dt         = 1.0;
    double trueX0     = 0.0;
    double trueY0     = 0.0;
    double trueVx     = 1.0;
    double trueVy     = 0.5;
    double measStdDev = 0.5;
    int    numSteps   = 100;
};

/// Build the same filter as example_2d.cpp.
kc::KalmanFilter buildFilter(const Scenario& s)
{
    kc::Matrix A(4, 4);
    A << 1.0, 0.0, s.dt, 0.0,
         0.0, 1.0, 0.0,  s.dt,
         0.0, 0.0, 1.0,  0.0,
         0.0, 0.0, 0.0,  1.0;

    kc::Matrix B;   // No control input.

    kc::Matrix H(2, 4);
    H << 1.0, 0.0, 0.0, 0.0,
         0.0, 1.0, 0.0, 0.0;

    kc::Matrix Q = kc::Matrix::Identity(4, 4) * 1e-4;

    kc::Matrix R = kc::Matrix::Identity(2, 2) * (s.measStdDev * s.measStdDev);

    kc::Matrix P0 = kc::Matrix::Identity(4, 4) * 1.0;

    kc::Vector x0 = kc::Vector::Zero(4);

    return kc::KalmanFilter(A, B, H, Q, R, P0, x0);
}

/// Result of a full simulation run.
struct RunResult
{
    std::vector<double> trueX;
    std::vector<double> trueY;
    std::vector<double> measX;
    std::vector<double> measY;
    std::vector<double> estX;
    std::vector<double> estY;
    std::vector<double> estVx;
    std::vector<double> estVy;
    std::vector<double> covTrace;
};

/// Run the 2D example simulation and collect per-step data.
RunResult runScenario(const Scenario& s, unsigned int seed)
{
    kc::KalmanFilter kf = buildFilter(s);

    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, s.measStdDev);

    RunResult r;
    r.trueX.reserve(s.numSteps);
    r.trueY.reserve(s.numSteps);
    r.measX.reserve(s.numSteps);
    r.measY.reserve(s.numSteps);
    r.estX.reserve(s.numSteps);
    r.estY.reserve(s.numSteps);
    r.estVx.reserve(s.numSteps);
    r.estVy.reserve(s.numSteps);
    r.covTrace.reserve(s.numSteps);

    for (int k = 0; k < s.numSteps; ++k)
    {
        const double trueX = s.trueX0 + s.trueVx * s.dt * k;
        const double trueY = s.trueY0 + s.trueVy * s.dt * k;
        const double measX = trueX + noise(rng);
        const double measY = trueY + noise(rng);

        kf.predict();

        kc::Vector z(2);
        z << measX, measY;
        kf.update(z);

        r.trueX.push_back(trueX);
        r.trueY.push_back(trueY);
        r.measX.push_back(measX);
        r.measY.push_back(measY);
        r.estX.push_back(kf.getState()(0));
        r.estY.push_back(kf.getState()(1));
        r.estVx.push_back(kf.getState()(2));
        r.estVy.push_back(kf.getState()(3));
        r.covTrace.push_back(kf.getCovariance().trace());
    }

    return r;
}

} // anonymous namespace

// ============================================================
// Tests
// ============================================================

TEST(Example2DScenario, PositionEstimateConvergesToTruth)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    EXPECT_NEAR(r.estX.back(), r.trueX.back(), 0.5)
        << "Final x estimate should track truth within measurement noise.";
    EXPECT_NEAR(r.estY.back(), r.trueY.back(), 0.5)
        << "Final y estimate should track truth within measurement noise.";
}

TEST(Example2DScenario, VelocityEstimateConvergesToTruth)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    // Filter starts with velocity guess (0, 0).
    EXPECT_NEAR(r.estVx.back(), s.trueVx, 0.1)
        << "vx should be recovered from position measurements alone.";
    EXPECT_NEAR(r.estVy.back(), s.trueVy, 0.1)
        << "vy should be recovered from position measurements alone.";
}

TEST(Example2DScenario, FilterBeatsRawMeasurementRMSE)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    double sumSqErrRaw    = 0.0;
    double sumSqErrFilter = 0.0;

    for (int k = 0; k < s.numSteps; ++k)
    {
        // 2D squared error = dx^2 + dy^2.
        const double errRawX    = r.measX[k] - r.trueX[k];
        const double errRawY    = r.measY[k] - r.trueY[k];
        const double errFilterX = r.estX[k]  - r.trueX[k];
        const double errFilterY = r.estY[k]  - r.trueY[k];

        sumSqErrRaw    += errRawX * errRawX + errRawY * errRawY;
        sumSqErrFilter += errFilterX * errFilterX + errFilterY * errFilterY;
    }

    const double rmseRaw    = std::sqrt(sumSqErrRaw    / s.numSteps);
    const double rmseFilter = std::sqrt(sumSqErrFilter / s.numSteps);

    EXPECT_LT(rmseFilter, rmseRaw)
        << "Filter 2D RMSE (" << rmseFilter
        << ") should be smaller than raw 2D RMSE (" << rmseRaw << ").";
}

TEST(Example2DScenario, CovarianceShrinksOverTime)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    EXPECT_GT(r.covTrace.front(), r.covTrace.back())
        << "Uncertainty should decrease as measurements accumulate.";
}

TEST(Example2DScenario, ReproducibleWithSameSeed)
{
    const Scenario s;
    const RunResult a = runScenario(s, /*seed=*/42);
    const RunResult b = runScenario(s, /*seed=*/42);

    ASSERT_EQ(a.estX.size(), b.estX.size());
    for (std::size_t k = 0; k < a.estX.size(); ++k)
    {
        EXPECT_DOUBLE_EQ(a.estX[k],  b.estX[k]);
        EXPECT_DOUBLE_EQ(a.estY[k],  b.estY[k]);
        EXPECT_DOUBLE_EQ(a.estVx[k], b.estVx[k]);
        EXPECT_DOUBLE_EQ(a.estVy[k], b.estVy[k]);
    }
}

TEST(Example2DScenario, WorksWithDifferentSeeds)
{
    const Scenario s;

    for (unsigned int seed : {1u, 7u, 42u, 100u, 2025u})
    {
        const RunResult r = runScenario(s, seed);

        EXPECT_NEAR(r.estVx.back(), s.trueVx, 0.15)
            << "vx convergence failed for seed " << seed;
        EXPECT_NEAR(r.estVy.back(), s.trueVy, 0.15)
            << "vy convergence failed for seed " << seed;

        EXPECT_LT(r.covTrace.back(), r.covTrace.front())
            << "Covariance shrinkage failed for seed " << seed;
    }
}