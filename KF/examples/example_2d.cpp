
// ============================================================
// KalmanCoreCPP
// ------------------------------------------------------------
// File     : example_2d.cpp
// Purpose  : 2D constant-velocity tracking demo.
//
// Simulates an object moving on a 2D plane at constant velocity,
// generates noisy (x, y) position measurements, and uses the
// Kalman Filter to estimate position AND velocity from position
// measurements alone.
//
// The filter is deliberately initialized with wrong velocity
// (0, 0) so convergence is observable.
//
// Output (stdout, CSV):
//     k,true_x,true_y,meas_x,meas_y,est_x,est_y,est_vx,est_vy
//
// Usage:
//     ./example_2d > trajectory_2d.csv
// ============================================================



#include <kalmancore/KalmanFilter.hpp>

#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <random>



struct SimulationConfig
{
    double dt            = 1.0;    // Timestep [s]

    double trueX0        = 0.0;    // True initial x position [m]
    double trueY0        = 0.0;    // True initial y position [m]

    double trueVx        = 1.0;    // True x-velocity [m/s]
    double trueVy        = 0.5;    // True y-velocity [m/s]

    double measStdDev    = 0.5;    // Position measurement noise std dev [m]

    int    numSteps      = 100;    // Number of iterations
    unsigned int rngSeed = 42;     // Fixed for reproducibility
};


// ------------------------------------------------------------
// Build the 2D constant-velocity Kalman Filter.
//
// State:       [x, y, vx, vy]^T
// Measurement: [x, y]
// ------------------------------------------------------------

kalmancore::KalmanFilter ConstantVelocity2DKF(const SimulationConfig& param)
{
    // State transition matrix (A)
    kalmancore::Matrix A(4, 4);
    A << 1.0, 0.0, param.dt, 0.0,
         0.0, 1.0, 0.0, param.dt,
         0.0, 0.0, 1.0, 0.0,
         0.0, 0.0, 0.0, 1.0;

    // Control input matrix (B) - not used in this example
    kalmancore::Matrix B;

    // Measurement matrix (H)
    kalmancore::Matrix H(2, 4);
    H << 1.0, 0.0, 0.0, 0.0,
         0.0, 1.0, 0.0, 0.0;

    // Process noise covariance (Q)
    kalmancore::Matrix Q = kalmancore::Matrix::Identity(4, 4) * 1e-4;

    // Measurement noise covariance (R)
    kalmancore::Matrix R = kalmancore::Matrix::Identity(2, 2) * param.measStdDev * param.measStdDev;

    // Initial state covariance (P0)
    kalmancore::Matrix P0 = kalmancore::Matrix::Identity(4, 4) * 1.0;

    // Initial state estimate (x0) - deliberately wrong velocity
    kalmancore::Vector x0 = kalmancore::Vector::Zero(4);

    return kalmancore::KalmanFilter(A, B, H, Q, R, P0, x0);
}


// ------------------------------------------------------------
// Entry point
// ------------------------------------------------------------

int main(){
    const SimulationConfig config;
    auto kf = ConstantVelocity2DKF(config);

    // Random number generator for measurement noise
    std::mt19937 rng(config.rngSeed);
    std::normal_distribution<double> noise(0.0, config.measStdDev);

    std::cout << "k,true_x,true_y,meas_x,meas_y,est_x,est_y,est_vx,est_vy\n";
    std::cout << std::fixed << std::setprecision(6);

    for(int k = 0; k < config.numSteps; ++k) {
        // Simulate true position
        const double trueX = config.trueX0 + config.trueVx * k * config.dt;
        const double trueY = config.trueY0 + config.trueVy * k * config.dt;

        // Simulate noisy measurement
        double measX = trueX + noise(rng);
        double measY = trueY + noise(rng);

        // Kalman Filter update
        kf.predict();
        kalmancore::Vector measurement(2);
        measurement << measX, measY;
        kf.update(measurement);

        // Get estimated state
        const kalmancore::Vector& estState = kf.getState();

        // Output results
        std::cout << k << ","
                  << trueX << "," << trueY << ","
                  << measX << "," << measY << ","
                  << estState(0) << "," << estState(1) << ","
                  << estState(2) << "," << estState(3) << "\n";
    }

    return EXIT_SUCCESS;
}