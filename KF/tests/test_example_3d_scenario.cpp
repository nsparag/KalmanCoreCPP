// ============================================================
// KalmanCoreCPP
// ------------------------------------------------------------
// File     : test_example_3d_scenario.cpp
// Purpose  : Scenario-level tests mirroring example_3d.cpp.
//
// Recreates the same 3D constant-velocity filter and simulation
// loop used in the 3D example and verifies convergence, RMSE
// improvement, covariance shrinkage, and reproducibility.
// ============================================================

#include <kalmancore/KalmanFilter.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

namespace kc = kalmancore;

// ============================================================
// Scenario parameters (mirror example_3d.cpp defaults)
// ============================================================

namespace
{

struct Scenario
{
    double dt         = 1.0;
    double trueX0     = 0.0;
    double trueY0     = 0.0;
    double trueZ0     = 0.0;
    double trueVx     = 1.0;
    double trueVy     = 0.5;
    double trueVz     = 0.25;
    double measStdDev = 0.5;
    int    numSteps   = 100;
};

/// Build the same filter as example_3d.cpp.
kc::KalmanFilter buildFilter(const Scenario& s)
{
    // --- State transition (6x6) ---
    kc::Matrix A = kc::Matrix::Identity(6, 6);
    A(0, 3) = s.dt;
    A(1, 4) = s.dt;
    A(2, 5) = s.dt;

    kc::Matrix B;   // No control input.

    // --- Measurement matrix (3x6): observe position only ---
    kc::Matrix H = kc::Matrix::Zero(3, 6);
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;
    H(2, 2) = 1.0;

    kc::Matrix Q = kc::Matrix::Identity(6, 6) * 1e-4;

    kc::Matrix R = kc::Matrix::Identity(3, 3) * (s.measStdDev * s.measStdDev);

    kc::Matrix P0 = kc::Matrix::Identity(6, 6) * 1.0;

    kc::Vector x0 = kc::Vector::Zero(6);

    return kc::KalmanFilter(A, B, H, Q, R, P0, x0);
}

/// Result of a full simulation run.
struct RunResult
{
    std::vector<double> trueX,  trueY,  trueZ;
    std::vector<double> measX,  measY,  measZ;
    std::vector<double> estX,   estY,   estZ;
    std::vector<double> estVx,  estVy,  estVz;
    std::vector<double> covTrace;
};

/// Run the 3D example simulation and collect per-step data.
RunResult runScenario(const Scenario& s, unsigned int seed)
{
    kc::KalmanFilter kf = buildFilter(s);

    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, s.measStdDev);

    RunResult r;
    const auto n = static_cast<std::size_t>(s.numSteps);
    r.trueX.reserve(n);  r.trueY.reserve(n);  r.trueZ.reserve(n);
    r.measX.reserve(n);  r.measY.reserve(n);  r.measZ.reserve(n);
    r.estX.reserve(n);   r.estY.reserve(n);   r.estZ.reserve(n);
    r.estVx.reserve(n);  r.estVy.reserve(n);  r.estVz.reserve(n);
    r.covTrace.reserve(n);

    for (int k = 0; k < s.numSteps; ++k)
    {
        const double trueX = s.trueX0 + s.trueVx * s.dt * k;
        const double trueY = s.trueY0 + s.trueVy * s.dt * k;
        const double trueZ = s.trueZ0 + s.trueVz * s.dt * k;

        const double measX = trueX + noise(rng);
        const double measY = trueY + noise(rng);
        const double measZ = trueZ + noise(rng);

        kf.predict();

        kc::Vector z(3);
        z << measX, measY, measZ;
        kf.update(z);

        r.trueX.push_back(trueX);
        r.trueY.push_back(trueY);
        r.trueZ.push_back(trueZ);
        r.measX.push_back(measX);
        r.measY.push_back(measY);
        r.measZ.push_back(measZ);
        r.estX.push_back(kf.getState()(0));
        r.estY.push_back(kf.getState()(1));
        r.estZ.push_back(kf.getState()(2));
        r.estVx.push_back(kf.getState()(3));
        r.estVy.push_back(kf.getState()(4));
        r.estVz.push_back(kf.getState()(5));
        r.covTrace.push_back(kf.getCovariance().trace());
    }

    return r;
}

} // anonymous namespace

// ============================================================
// Tests
// ============================================================

TEST(Example3DScenario, PositionEstimateConvergesToTruth)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    EXPECT_NEAR(r.estX.back(), r.trueX.back(), 0.5)
        << "Final x estimate should track truth within measurement noise.";
    EXPECT_NEAR(r.estY.back(), r.trueY.back(), 0.5)
        << "Final y estimate should track truth within measurement noise.";
    EXPECT_NEAR(r.estZ.back(), r.trueZ.back(), 0.5)
        << "Final z estimate should track truth within measurement noise.";
}

TEST(Example3DScenario, VelocityEstimateConvergesToTruth)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    // Filter starts with velocity guess (0, 0, 0).
    EXPECT_NEAR(r.estVx.back(), s.trueVx, 0.1)
        << "vx should be recovered from position measurements alone.";
    EXPECT_NEAR(r.estVy.back(), s.trueVy, 0.1)
        << "vy should be recovered from position measurements alone.";
    EXPECT_NEAR(r.estVz.back(), s.trueVz, 0.1)
        << "vz should be recovered from position measurements alone.";
}

TEST(Example3DScenario, FilterBeatsRawMeasurementRMSE)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    double sumSqErrRaw    = 0.0;
    double sumSqErrFilter = 0.0;

    for (int k = 0; k < s.numSteps; ++k)
    {
        // 3D squared error = dx^2 + dy^2 + dz^2.
        const double errRawX    = r.measX[k] - r.trueX[k];
        const double errRawY    = r.measY[k] - r.trueY[k];
        const double errRawZ    = r.measZ[k] - r.trueZ[k];

        const double errFilterX = r.estX[k]  - r.trueX[k];
        const double errFilterY = r.estY[k]  - r.trueY[k];
        const double errFilterZ = r.estZ[k]  - r.trueZ[k];

        sumSqErrRaw    += errRawX    * errRawX
                        + errRawY    * errRawY
                        + errRawZ    * errRawZ;
        sumSqErrFilter += errFilterX * errFilterX
                        + errFilterY * errFilterY
                        + errFilterZ * errFilterZ;
    }

    const double rmseRaw    = std::sqrt(sumSqErrRaw    / s.numSteps);
    const double rmseFilter = std::sqrt(sumSqErrFilter / s.numSteps);

    EXPECT_LT(rmseFilter, rmseRaw)
        << "Filter 3D RMSE (" << rmseFilter
        << ") should be smaller than raw 3D RMSE (" << rmseRaw << ").";
}

TEST(Example3DScenario, CovarianceShrinksOverTime)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    EXPECT_GT(r.covTrace.front(), r.covTrace.back())
        << "Uncertainty should decrease as measurements accumulate.";
}

TEST(Example3DScenario, ReproducibleWithSameSeed)
{
    const Scenario s;
    const RunResult a = runScenario(s, /*seed=*/42);
    const RunResult b = runScenario(s, /*seed=*/42);

    ASSERT_EQ(a.estX.size(), b.estX.size());
    for (std::size_t k = 0; k < a.estX.size(); ++k)
    {
        EXPECT_DOUBLE_EQ(a.estX[k],  b.estX[k]);
        EXPECT_DOUBLE_EQ(a.estY[k],  b.estY[k]);
        EXPECT_DOUBLE_EQ(a.estZ[k],  b.estZ[k]);
        EXPECT_DOUBLE_EQ(a.estVx[k], b.estVx[k]);
        EXPECT_DOUBLE_EQ(a.estVy[k], b.estVy[k]);
        EXPECT_DOUBLE_EQ(a.estVz[k], b.estVz[k]);
    }
}

TEST(Example3DScenario, WorksWithDifferentSeeds)
{
    const Scenario s;

    for (unsigned int seed : {1u, 7u, 42u, 100u, 2025u})
    {
        const RunResult r = runScenario(s, seed);

        EXPECT_NEAR(r.estVx.back(), s.trueVx, 0.15)
            << "vx convergence failed for seed " << seed;
        EXPECT_NEAR(r.estVy.back(), s.trueVy, 0.15)
            << "vy convergence failed for seed " << seed;
        EXPECT_NEAR(r.estVz.back(), s.trueVz, 0.15)
            << "vz convergence failed for seed " << seed;

        EXPECT_LT(r.covTrace.back(), r.covTrace.front())
            << "Covariance shrinkage failed for seed " << seed;
    }
}