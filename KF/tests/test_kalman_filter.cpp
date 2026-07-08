
// ============================================================
// KalmanCoreCPP
// ------------------------------------------------------------
// File     : test_kalman_filter.cpp
// Purpose  : Unit tests for the Linear Kalman Filter.
// ============================================================


#include <kalmancore/KalmanFilter.hpp>

#include <gtest/gtest.h>

#include <random>

TEST(KalmanFilterSanity, HeaderIncludesCompile)
{
    SUCCEED();
}


// ============================================================
// Fixture: 1D constant-velocity model
// ------------------------------------------------------------
// State:       x = [position, velocity]^T
// Measurement: z = [position]
// No control input in this fixture (B is empty).
// ============================================================

class KalmanFilter1DTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        const double dt = 1.0;

        // Define system matrices for a 1D constant-velocity model
        A_ = kalmancore::Matrix(2, 2);
        A_ << 1.0, dt,
              0.0, 1.0;

        B_ = kalmancore::Matrix(0, 0); // No control input

        H_ = kalmancore::Matrix(1, 2);
        H_ << 1.0, 0.0;

        Q_ = kalmancore::Matrix::Identity(2, 2) * 1e-4;

        R_ = kalmancore::Matrix::Identity(1, 1) * 1e-2;
        
        P0_ = kalmancore::Matrix::Identity(2, 2) * 1.0;

        x0_ = kalmancore::Vector::Zero(2);
    }

        kalmancore::Matrix A_;
        kalmancore::Matrix B_;
        kalmancore::Matrix H_;
        kalmancore::Matrix Q_;
        kalmancore::Matrix R_;
        kalmancore::Matrix P0_;
        kalmancore::Vector x0_;
};


// ============================================================
// Fixture smoke test: proves the fixture itself constructs
// a valid filter without throwing.
// ============================================================

TEST_F(KalmanFilter1DTest, FixtureConstructsValidFilter)
{
    EXPECT_NO_THROW({
        kalmancore::KalmanFilter(A_, B_, H_, Q_, R_, P0_, x0_);
    });
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_ReportsCorrectStateDimensions_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);
    EXPECT_EQ(kf.getStateDimension(), 2);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_ReportsCorrectMeasurementDimensions_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);
    EXPECT_EQ(kf.getMeasurementDimension(), 1);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_InitialStateAndCovariance_Test)
{
    kalmancore::Vector x0(2);
    x0 << 3.0, -1.5;
    
    kalmancore::Matrix P0 = kalmancore::Matrix::Identity(2, 2) * 0.5;

    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0, x0);

    EXPECT_TRUE(kf.getState().isApprox(x0));
    EXPECT_TRUE(kf.getCovariance().isApprox(P0));
}


// ============================================================
// Dimension validation
// ===========================================================

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_Throw_whenAisNotSquare_Test)
{
    // Invalid A matrix (not square)
    kalmancore::Matrix A_invalid(2, 3);
    A_invalid << 1.0, 0.0, 0.0,
                 0.0, 1.0, 0.0;

    EXPECT_THROW({
        kalmancore::KalmanFilter kf(A_invalid, B_, H_, Q_, R_, P0_, x0_);
    }, std::invalid_argument);
}


TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_Throw_whenHhasIncompatibleColumns_Test)
{
    // Invalid H matrix (incompatible columns with A)
    kalmancore::Matrix H_invalid(1, 3);
    H_invalid << 1.0, 0.0, 0.0;

    EXPECT_THROW({
        kalmancore::KalmanFilter kf(A_, B_, H_invalid, Q_, R_, P0_, x0_);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_Throw_whenQhasIncompatibleSize_Test)
{
    // Invalid Q matrix (incompatible size with A)
    kalmancore::Matrix Q_invalid(3, 3);
    Q_invalid << 1e-4, 0.0, 0.0,
                 0.0, 1e-4, 0.0,
                 0.0, 0.0, 1e-4;

    EXPECT_THROW({
        kalmancore::KalmanFilter kf(A_, B_, H_, Q_invalid, R_, P0_, x0_);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_Throw_whenRhasIncompatibleSize_Test)
{
    // Invalid R matrix (incompatible size with H)
    kalmancore::Matrix R_invalid(2, 2);
    R_invalid << 1e-2, 0.0,
                 0.0, 1e-2;

    EXPECT_THROW({
        kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_invalid, P0_, x0_);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_Throw_whenP0hasIncompatibleSize_Test)
{
    // Invalid P0 matrix (incompatible size with A)
    kalmancore::Matrix P0_invalid(3, 3);
    P0_invalid << 1.0, 0.0, 0.0,
                  0.0, 1.0, 0.0,
                  0.0, 0.0, 1.0;

    EXPECT_THROW({
        kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_invalid, x0_);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_Throw_whenx0hasIncompatibleSize_Test)
{
    // Invalid x0 vector (incompatible size with A)
    kalmancore::Vector x0_invalid(3);
    x0_invalid << 1.0, 2.0, 3.0;

    EXPECT_THROW({
        kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_invalid);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_Throw_whenPredictWithControlInputAndBNotDefined_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    kalmancore::Vector control_input(1);
    control_input << 1.0;

    EXPECT_THROW({
        kf.predict(control_input);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_Throw_whenPredictWithControlInputAndIncompatibleSize_Test)
{
    // Define a B matrix for control input
    kalmancore::Matrix B_defined(2, 1);
    B_defined << 0.5,
                 1.0;

    kalmancore::KalmanFilter kf(A_, B_defined, H_, Q_, R_, P0_, x0_);

    // Control input with incompatible size
    kalmancore::Vector control_input_invalid(2);
    control_input_invalid << 1.0, 2.0;

    EXPECT_THROW({
        kf.predict(control_input_invalid);
    }, std::invalid_argument);
}



// ============================================================
// Predict step Verification
// Verifies:
//   - Numerical correctness of the state equation.
//   - Covariance uncertainty grows during prediction.
//   - Control-input overload works and validates properly.
// ===========================================================

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithoutControlInput_Test)
{
    
    kalmancore::Vector x0(2);
    x0 << 0.0, 1.0; // Initial: position = 0, velocity = 1. dt = 1.
    
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0);

    // Perform prediction step
    kf.predict();

    // After one prediction: position should advance by velocity * dt.
    EXPECT_NEAR(kf.getState()(0), 1.0, 1e-12);
    EXPECT_NEAR(kf.getState()(1), 1.0, 1e-12);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithControlInput_Test)
{
    // Define a B matrix for control input
    kalmancore::Matrix B_defined(2, 1);
    B_defined << 0.5,
                 1.0;

    kalmancore::Vector x0(2);
    x0 << 0.0, 1.0; // Initial: position = 0, velocity = 1. dt = 1.

    kalmancore::KalmanFilter kf(A_, B_defined, H_, Q_, R_, P0_, x0);

    // Control input: acceleration = 2.0
    kalmancore::Vector control_input(1);
    control_input << 2.0;

    // Perform prediction step with control input
    kf.predict(control_input);

    // After one prediction: position should advance by velocity * dt + 0.5 * acceleration * dt^2
    EXPECT_NEAR(kf.getState()(0), 2.0, 1e-12); // position = 0 + 1*1 + 0.5*2*1^2 = 2
    EXPECT_NEAR(kf.getState()(1), 3.0, 1e-12); // velocity = 1 + 2*1 = 3
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepCovarianceGrowth_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Store initial covariance
    kalmancore::Matrix P_initial = kf.getCovariance();

    // Perform prediction step
    kf.predict();

    // After prediction, the covariance should have grown due to process noise
    EXPECT_TRUE((kf.getCovariance() - P_initial).trace() > 0);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithControlInputAndIncompatibleSize_Test)
{
    // Define a B matrix for control input
    kalmancore::Matrix B_defined(2, 1);
    B_defined << 0.5,
                 1.0;

    kalmancore::KalmanFilter kf(A_, B_defined, H_, Q_, R_, P0_, x0_);

    // Control input with incompatible size
    kalmancore::Vector control_input_invalid(2);
    control_input_invalid << 1.0, 2.0;

    EXPECT_THROW({
        kf.predict(control_input_invalid);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithControlInputAndBNotDefined_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    kalmancore::Vector control_input(1);
    control_input << 1.0;

    EXPECT_THROW({
        kf.predict(control_input);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithControlInputAndBDefined_Test)
{
    // Define a B matrix for control input
    kalmancore::Matrix B_defined(2, 1);
    B_defined << 0.5,
                 1.0;

    kalmancore::KalmanFilter kf(A_, B_defined, H_, Q_, R_, P0_, x0_);

    // Control input: acceleration = 2.0
    kalmancore::Vector control_input(1);
    control_input << 2.0;

    // Perform prediction step with control input
    EXPECT_NO_THROW({
        kf.predict(control_input);
    });
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithoutControlInputAndBDefined_Test)
{
    // Define a B matrix for control input
    kalmancore::Matrix B_defined(2, 1);
    B_defined << 0.5,
                 1.0;

    kalmancore::KalmanFilter kf(A_, B_defined, H_, Q_, R_, P0_, x0_);

    // Perform prediction step without control input
    EXPECT_NO_THROW({
        kf.predict();
    });
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithoutControlInputAndBNotDefined_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Perform prediction step without control input
    EXPECT_NO_THROW({
        kf.predict();
    });
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithControlInputAndBDefinedAndIncompatibleSize_Test)
{
    // Define a B matrix for control input
    kalmancore::Matrix B_defined(2, 1);
    B_defined << 0.5,
                 1.0;

    kalmancore::KalmanFilter kf(A_, B_defined, H_, Q_, R_, P0_, x0_);

    // Control input with incompatible size
    kalmancore::Vector control_input_invalid(2);
    control_input_invalid << 1.0, 2.0;

    EXPECT_THROW({
        kf.predict(control_input_invalid);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithControlInputAndBNotDefinedAndIncompatibleSize_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Control input with incompatible size
    kalmancore::Vector control_input_invalid(2);
    control_input_invalid << 1.0, 2.0;

    EXPECT_THROW({
        kf.predict(control_input_invalid);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithControlInputAndBDefinedAndCompatibleSize_Test)
{
    // Define a B matrix for control input
    kalmancore::Matrix B_defined(2, 1);
    B_defined << 0.5,
                 1.0;

    kalmancore::KalmanFilter kf(A_, B_defined, H_, Q_, R_, P0_, x0_);

    // Control input with compatible size
    kalmancore::Vector control_input(1);
    control_input << 2.0;

    EXPECT_NO_THROW({
        kf.predict(control_input);
    });
}


TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_PredictStepWithControlInputAndBNotDefinedAndCompatibleSize_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Control input with compatible size
    kalmancore::Vector control_input(1);
    control_input << 2.0;

    EXPECT_THROW({
        kf.predict(control_input);
    }, std::invalid_argument);
}



// ============================================================
// Update step
// Verifies:
//   - Uncertainty reduction (fundamental KF property).
//   - Direction of state correction.
//   - Numerical correctness of the Kalman gain application.
//   - Dimension validation on the measurement.
//   - Covariance symmetry preservation (Joseph form).
// ============================================================

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_UpdateStepReducesUncertainty_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Store initial covariance
    kalmancore::Matrix P_initial = kf.getCovariance();

    // Simulate a measurement
    kalmancore::Vector measurement(1);
    measurement << 0.5;

    // Perform update step
    kf.update(measurement);

    // After update, the covariance should have decreased (uncertainty reduced)
    EXPECT_TRUE((P_initial - kf.getCovariance()).trace() > 0);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_UpdateStepWithIncompatibleMeasurementSize_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Simulate a measurement with incompatible size
    kalmancore::Vector measurement_invalid(2);
    measurement_invalid << 0.5, 1.0;

    EXPECT_THROW({
        kf.update(measurement_invalid);
    }, std::invalid_argument);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_UpdateStepCorrectsStateInExpectedDirection_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Simulate a measurement that is greater than the predicted position
    kalmancore::Vector measurement(1);
    measurement << 1.0;

    // Store initial state
    kalmancore::Vector x_initial = kf.getState();

    // Perform update step
    kf.update(measurement);

    // After update, the position estimate should have increased
    EXPECT_GT(kf.getState()(0), x_initial(0));
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_UpdateStepPreservesCovarianceSymmetry_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Simulate a measurement
    kalmancore::Vector measurement(1);
    measurement << 0.5;


    for (int i = 0; i < 50; ++i)
    {
        // Perform update step
        kf.predict();
        kf.update(measurement);
    }
    // After update, the covariance matrix should remain symmetric
    EXPECT_TRUE(kf.getCovariance().isApprox(kf.getCovariance().transpose()));
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_UpdateStepNumericalCorrectness_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    kf.predict();

    // Simulate a measurement
    kalmancore::Vector measurement(1);
    measurement << 0.5;

    // Perform update step
    kf.update(measurement);

    // Manually compute expected state and covariance after update
    kalmancore::Matrix P_pred = A_ * P0_ * A_.transpose() + Q_;
    kalmancore::Matrix S = H_ * P_pred * H_.transpose() + R_;
    kalmancore::Matrix K = P_pred * H_.transpose() * S.inverse();
    kalmancore::Vector x_pred = A_ * x0_;
    kalmancore::Vector y = measurement - H_ * x_pred;
    kalmancore::Vector x_expected = x_pred + K * y;
    kalmancore::Matrix P_expected = (kalmancore::Matrix::Identity(2, 2) - K * H_) * P_pred;

    EXPECT_TRUE(kf.getState().isApprox(x_expected, 1e-12));
    EXPECT_TRUE(kf.getCovariance().isApprox(P_expected, 1e-12));
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_UpdateStepWithMultipleMeasurements_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Simulate a series of measurements
    std::vector<kalmancore::Vector> measurements = {
        (kalmancore::Vector(1) << 0.5).finished(),
        (kalmancore::Vector(1) << 1.0).finished(),
        (kalmancore::Vector(1) << 1.5).finished()
    };

    for (const auto& measurement : measurements)
    {
        kf.predict();
        kf.update(measurement);
    }

    // After multiple updates, the state should be closer to the last measurement
    EXPECT_NEAR(kf.getState()(0), 1.5, 0.5); // Allow some tolerance due to process noise
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_UpdateStepWithMeasurementNoise_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Simulate a measurement with noise
    kalmancore::Vector measurement(1);
    measurement << 0.5 + 0.1; // True position + noise

    // Perform update step
    kf.update(measurement);

    // The state should be updated towards the noisy measurement
    EXPECT_GT(kf.getState()(0), x0_(0)); // Position should increase from initial 0.0
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_UpdateStepWithLargeMeasurementNoise_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Simulate a measurement with large noise
    kalmancore::Vector measurement(1);
    measurement << 10.0; // Large deviation from initial state

    // Perform update step
    kf.update(measurement);

    // The state should be updated towards the measurement, but not fully due to high uncertainty
    EXPECT_GT(kf.getState()(0), x0_(0)); // Position should increase from initial 0.0
    EXPECT_LT(kf.getState()(0), 10.0);   // Position should not reach the noisy measurement fully
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_UpdateMovesStateTowardMeasurement_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Simulate a measurement that is greater than the predicted position
    kalmancore::Vector measurement(1);
    measurement << 5.0;

    // Store initial state
    kalmancore::Vector x_initial = kf.getState();

    // Perform update step
    kf.update(measurement);

    // After update, the position estimate should have increased towards the measurement
    EXPECT_GT(kf.getState()(0), x_initial(0));
}


// ============================================================
// End-to-end convergence
// System-level tests: run the filter over many iterations and
// verify that it converges, denoises, and infers unobserved
// states as a real Kalman Filter should.
//
// Random seed is fixed for reproducibility.
// ============================================================

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_ConvergesToConstantMeasurement_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    const double truePosition = 10.0;
    // Simulate a series of constant measurements
    kalmancore::Vector measurement(1);
    measurement << truePosition;

    for (int i = 0; i < 100; ++i)
    {
        kf.predict();
        kf.update(measurement);
    }

    // After many updates, the state should converge close to the measurement
    EXPECT_NEAR(kf.getState()(0), truePosition, 1e-2); // Allow some tolerance due to process noise
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_ConvergesToNoisyMeasurements_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    const double truePosition = 10.0;
    // Simulate a series of noisy measurements around the true position
    std::vector<kalmancore::Vector> measurements;
    for (int i = 0; i < 100; ++i)
    {
        kalmancore::Vector measurement(1);
        measurement << truePosition + ((rand() % 100) / 100.0 - 0.5); // True position + noise
        measurements.push_back(measurement);
    }

    for (const auto& measurement : measurements)
    {
        kf.predict();
        kf.update(measurement);
    }

    // After many updates, the state should converge close to the true position
    EXPECT_NEAR(kf.getState()(0), truePosition, 1.0); // Allow some tolerance due to process noise
}


TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_EndToEndConvergence_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Simulate a series of noisy measurements around a true position
    std::vector<kalmancore::Vector> measurements;
    for (int i = 0; i < 100; ++i)
    {
        kalmancore::Vector measurement(1);
        measurement << 10.0 + ((rand() % 100) / 100.0 - 0.5); // True position + noise
        measurements.push_back(measurement);
    }

    for (const auto& measurement : measurements)
    {
        kf.predict();
        kf.update(measurement);
    }

    // After many updates, the state should converge close to the true position
    EXPECT_NEAR(kf.getState()(0), 10.0, 1.0); // Allow some tolerance due to process noise
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_EndToEndConvergenceWithoutControlInput_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Simulate a series of noisy measurements around a true position
    std::vector<kalmancore::Vector> measurements;
    for (int i = 0; i < 100; ++i)
    {
        kalmancore::Vector measurement(1);
        measurement << 10.0 + ((rand() % 100) / 100.0 - 0.5); // True position + noise
        measurements.push_back(measurement);
    }

    for (const auto& measurement : measurements)
    {
        kf.predict();
        kf.update(measurement);
    }

    // After many updates, the state should converge close to the true position
    EXPECT_NEAR(kf.getState()(0), 10.0, 1.0); // Allow some tolerance due to process noise
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_CovarianceShrinksWithRepeatedMeasurements_Test)
{
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0_);

    // Simulate a series of identical measurements
    kalmancore::Vector measurement(1);
    measurement << 10.0;

    for (int i = 0; i < 100; ++i)
    {
        kf.predict();
        kf.update(measurement);
    }

    // After many updates, the covariance should have decreased significantly
    EXPECT_LT(kf.getCovariance().trace(), P0_.trace());
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_FilterBeatsRawMeasurementRMSE_Test)
{

    // True constant-velocity trajectory.
    const double truePos0 = 0.0;
    const double trueVel  = 1.0;
    const double dt       = 1.0;
    const int    numSteps = 200;

    // Measurement noise standard deviation.
    const double sigma = 0.5;

    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, sigma);

    // Start filter with zero initial guess.
    kalmancore::Vector x0 = kalmancore::Vector::Zero(2);
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0);

    double sumSqErrRaw     = 0.0;
    double sumSqErrFilter  = 0.0;

    for (int k = 0; k < numSteps; ++k)
    {
        const double truePos = truePos0 + trueVel * dt * k;
        const double measurement = truePos + noise(rng);

        kf.predict();

        kalmancore::Vector z(1);
        z << measurement;
        kf.update(z);

        const double errRaw    = measurement - truePos;
        const double errFilter = kf.getState()(0) - truePos;

        sumSqErrRaw    += errRaw    * errRaw;
        sumSqErrFilter += errFilter * errFilter;
    }

    const double rmseRaw    = std::sqrt(sumSqErrRaw    / numSteps);
    const double rmseFilter = std::sqrt(sumSqErrFilter / numSteps);

    EXPECT_LT(rmseFilter, rmseRaw);
}

TEST_F(KalmanFilter1DTest, KalmanFilter1DTest_FilterConvergesToTrueState_Test)
{
    // True constant-velocity trajectory.
    const double truePos0 = 0.0;
    const double trueVel  = 1.0;
    const double dt       = 1.0;
    const int    numSteps = 200;

    // Measurement noise standard deviation.
    const double sigma = 0.5;

    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, sigma);

    // Start filter with zero initial guess.
    kalmancore::Vector x0 = kalmancore::Vector::Zero(2);
    kalmancore::KalmanFilter kf(A_, B_, H_, Q_, R_, P0_, x0);

    for (int k = 0; k < numSteps; ++k)
    {
        const double truePos = truePos0 + trueVel * dt * k;
        const double measurement = truePos + noise(rng);

        kf.predict();

        kalmancore::Vector z(1);
        z << measurement;
        kf.update(z);
    }

    // After many steps, the filter's state should be close to the true state.
    EXPECT_NEAR(kf.getState()(0), truePos0 + trueVel * dt * (numSteps - 1), 1.0); // Position
    EXPECT_NEAR(kf.getState()(1), trueVel, 1.0); // Velocity
}

