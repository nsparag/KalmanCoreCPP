// ============================================================
// KalmanCoreCPP
// ------------------------------------------------------------
// File     : test_example_1d_scenario.cpp
// Purpose  : Scenario-level tests mirroring example_1d.cpp.
//
// These tests recreate the same filter and simulation loop used
// in the 1D example and verify convergence, RMSE improvement,
// covariance shrinkage, and reproducibility.
// ============================================================

#include <kalmancore/KalmanFilter.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

namespace kc = kalmancore;

// ============================================================
// Scenario parameters (mirror example_1d.cpp defaults)
// ============================================================

namespace
{

struct Scenario
{
    double dt         = 1.0;
    double truePos0   = 0.0;
    double trueVel    = 1.0;
    double measStdDev = 0.5;
    int    numSteps   = 50;
};

/// Build the same filter as example_1d.cpp.
kc::KalmanFilter buildFilter(const Scenario& s)
{
    kc::Matrix A(2, 2);
    A << 1.0, s.dt,
         0.0, 1.0;

    kc::Matrix B;   // No control input.

    kc::Matrix H(1, 2);
    H << 1.0, 0.0;

    kc::Matrix Q = kc::Matrix::Identity(2, 2) * 1e-4;

    kc::Matrix R(1, 1);
    R << s.measStdDev * s.measStdDev;

    kc::Matrix P0 = kc::Matrix::Identity(2, 2) * 1.0;

    kc::Vector x0 = kc::Vector::Zero(2);

    return kc::KalmanFilter(A, B, H, Q, R, P0, x0);
}

/// Result of a full simulation run.
struct RunResult
{
    std::vector<double> truePos;
    std::vector<double> measPos;
    std::vector<double> estPos;
    std::vector<double> estVel;
    std::vector<double> covTrace;
};

/// Run the 1D example simulation and collect per-step data.
RunResult runScenario(const Scenario& s, unsigned int seed)
{
    kc::KalmanFilter kf = buildFilter(s);

    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, s.measStdDev);

    RunResult r;
    r.truePos.reserve(s.numSteps);
    r.measPos.reserve(s.numSteps);
    r.estPos.reserve(s.numSteps);
    r.estVel.reserve(s.numSteps);
    r.covTrace.reserve(s.numSteps);

    for (int k = 0; k < s.numSteps; ++k)
    {
        const double truePos = s.truePos0 + s.trueVel * s.dt * k;
        const double measPos = truePos + noise(rng);

        kf.predict();

        kc::Vector z(1);
        z << measPos;
        kf.update(z);

        r.truePos.push_back(truePos);
        r.measPos.push_back(measPos);
        r.estPos.push_back(kf.getState()(0));
        r.estVel.push_back(kf.getState()(1));
        r.covTrace.push_back(kf.getCovariance().trace());
    }

    return r;
}

} // anonymous namespace

// ============================================================
// Tests
// ============================================================

TEST(Example1DScenario, PositionEstimateConvergesToTruth)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    // Compare final estimate to final truth.
    const double finalTrue = r.truePos.back();
    const double finalEst  = r.estPos.back();

    EXPECT_NEAR(finalEst, finalTrue, 0.5)
        << "Final position estimate should track truth within measurement noise.";
}

TEST(Example1DScenario, VelocityEstimateConvergesToTruth)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    // Filter starts with velocity guess = 0.0.
    // After 50 steps it should recover the true velocity.
    EXPECT_NEAR(r.estVel.back(), s.trueVel, 0.1)
        << "Velocity should be recovered from position measurements alone.";
}

TEST(Example1DScenario, FilterBeatsRawMeasurementRMSE)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    double sumSqErrRaw    = 0.0;
    double sumSqErrFilter = 0.0;

    for (int k = 0; k < s.numSteps; ++k)
    {
        const double errRaw    = r.measPos[k] - r.truePos[k];
        const double errFilter = r.estPos[k]  - r.truePos[k];
        sumSqErrRaw    += errRaw    * errRaw;
        sumSqErrFilter += errFilter * errFilter;
    }

    const double rmseRaw    = std::sqrt(sumSqErrRaw    / s.numSteps);
    const double rmseFilter = std::sqrt(sumSqErrFilter / s.numSteps);

    EXPECT_LT(rmseFilter, rmseRaw)
        << "Filter RMSE (" << rmseFilter
        << ") should be smaller than raw RMSE (" << rmseRaw << ").";
}

TEST(Example1DScenario, CovarianceShrinksOverTime)
{
    const Scenario s;
    const RunResult r = runScenario(s, /*seed=*/42);

    // Covariance at step 0 (after first update) must be larger
    // than covariance at the final step.
    EXPECT_GT(r.covTrace.front(), r.covTrace.back())
        << "Uncertainty should decrease as measurements accumulate.";
}

TEST(Example1DScenario, ReproducibleWithSameSeed)
{
    const Scenario s;
    const RunResult a = runScenario(s, /*seed=*/42);
    const RunResult b = runScenario(s, /*seed=*/42);

    ASSERT_EQ(a.estPos.size(), b.estPos.size());
    for (std::size_t k = 0; k < a.estPos.size(); ++k)
    {
        EXPECT_DOUBLE_EQ(a.estPos[k], b.estPos[k]);
        EXPECT_DOUBLE_EQ(a.estVel[k], b.estVel[k]);
    }
}

TEST(Example1DScenario, WorksWithDifferentSeeds)
{
    const Scenario s;

    // The convergence properties should hold regardless of the seed.
    for (unsigned int seed : {1u, 7u, 42u, 100u, 2025u})
    {
        const RunResult r = runScenario(s, seed);

        EXPECT_NEAR(r.estVel.back(), s.trueVel, 0.15)
            << "Velocity convergence failed for seed " << seed;

        EXPECT_LT(r.covTrace.back(), r.covTrace.front())
            << "Covariance shrinkage failed for seed " << seed;
    }
}