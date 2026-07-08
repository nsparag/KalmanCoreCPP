// ============================================================
// KalmanCoreCPP
// ------------------------------------------------------------
// File     : example_1d.cpp
// Purpose  : 1D constant-velocity tracking demo.
//
// This example simulates an object moving at a constant velocity,
// generates noisy position measurements, and uses the Kalman
// Filter to estimate position and velocity.
//
// The filter is deliberately initialized with a wrong velocity
// guess (0.0) so we can observe convergence.
//
// Output is written to stdout in CSV format:
//     k,true_pos,meas_pos,est_pos,est_vel
//
// Redirect to a file to plot later:
//     ./example_1d > trajectory.csv
// ============================================================

#include <kalmancore/KalmanFilter.hpp>
#include <iostream>
#include <random>
#include <iomanip>
#include <cstdlib>


// ------------------------------------------------------------
// Simulation parameters
// ------------------------------------------------------------

struct SimulationParams
{
    double dt           = 1.0;          // Time step [s]
    double trueVel      = 1.0;          // True constant velocity [m/s]
    double truePos0     = 0.0;          // True initial position [m]
    double measNoiseStd = 0.5;          // Measurement noise standard deviation [m]
    int numSteps        = 100;          // Number of simulation steps
    int seed            = 42;           // Random seed for reproducibility
};


// ------------------------------------------------------------
// Build the constant-velocity Kalman Filter.
// ------------------------------------------------------------


kalmancore::KalmanFilter ConstantVelocityKF(const SimulationParams& params)
{
    kalmancore::Matrix A(2, 2); // State transition matrix
    A << 1.0, params.dt,
         0.0, 1.0;
    
    kalmancore::Matrix B; // Control input matrix (not used here)

    kalmancore::Matrix H(1, 2); // Measurement matrix
    H << 1.0, 0.0; // We only measure position

    kalmancore::Matrix Q = kalmancore::Matrix::Identity(2, 2) * 1e-4; // Process noise covariance

    kalmancore::Matrix R(1, 1); // Measurement noise covariance
    R << params.measNoiseStd * params.measNoiseStd;

    kalmancore::Matrix P0 = kalmancore::Matrix::Identity(2, 2) * 1.0; // Initial state covariance

    kalmancore::Vector x0(2); // Initial state estimate
    x0 << params.truePos0, 0.0; // Start with true position

    return kalmancore::KalmanFilter(A, B, H, Q, R, P0, x0);
}


// ------------------------------------------------------------
// Entry point
// ------------------------------------------------------------

int main(){
    const SimulationParams params;

    kalmancore::KalmanFilter kf = ConstantVelocityKF(params);

    // Random number generator for measurement noise
    std::mt19937 rng(params.seed);
    std::normal_distribution<double> noise_dist(0.0, params.measNoiseStd);

    std::cout << "k,true_pos,meas_pos,est_pos,est_vel\n";
    std::cout << std::fixed << std::setprecision(6);

    for(int k = 0; k < params.numSteps; ++k) {
        
        // Simulate true position and noisy measurement
        const double truePos = params.truePos0 + params.trueVel * k * params.dt;
        double measPos = truePos + noise_dist(rng);

        // Kalman Filter update
        kf.predict();
        kalmancore::Vector measurement(1);
        measurement << measPos;
        kf.update(measurement);

        const kalmancore::Vector& estState = kf.getState();
        std::cout << k << "," << truePos << "," << measPos << "," 
                  << estState(0) << "," << estState(1) << "\n";
    }

    return EXIT_SUCCESS;
}