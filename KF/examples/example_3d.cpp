// ============================================================
// KalmanCoreCPP
// ------------------------------------------------------------
// File     : example_3d.cpp
// Purpose  : 3D constant-velocity tracking demo.
//
// Simulates an object moving in 3D space at constant velocity,
// generates noisy (x, y, z) position measurements, and uses the
// Kalman Filter to estimate position AND velocity in all three
// axes from position measurements alone.
//
// The filter is deliberately initialized with wrong velocity
// (0, 0, 0) so convergence is observable.
//
// Output (stdout, CSV):
//     k,true_x,true_y,true_z,meas_x,meas_y,meas_z,
//     est_x,est_y,est_z,est_vx,est_vy,est_vz
//
// Usage:
//     ./example_3d > trajectory_3d.csv
// ============================================================

#include <kalmancore/KalmanFilter.hpp>

#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <random>

// ------------------------------------------------------------
// Simulation parameters
// ------------------------------------------------------------

struct SimulationConfig
{
    double dt            = 1.0;    // Timestep [s]

    double trueX0        = 0.0;    // True initial x position [m]
    double trueY0        = 0.0;    // True initial y position [m]
    double trueZ0        = 0.0;    // True initial z position [m]

    double trueVx        = 1.0;    // True x-velocity [m/s]
    double trueVy        = 0.5;    // True y-velocity [m/s]
    double trueVz        = 0.25;   // True z-velocity [m/s]

    double measStdDev    = 0.5;    // Position measurement noise std dev [m]

    int    numSteps      = 100;    // Number of iterations
    unsigned int rngSeed = 42;     // Fixed for reproducibility
};

// ------------------------------------------------------------
// Build the 3D constant-velocity Kalman Filter.
//
// State:       [x, y, z, vx, vy, vz]^T
// Measurement: [x, y, z]
// ------------------------------------------------------------

kalmancore::KalmanFilter ConstantVelocity3DKF(const SimulationConfig& cfg)
{
    using kalmancore::Matrix;
    using kalmancore::Vector;

    // --- State transition (6x6): position += velocity * dt --------
    Matrix A = Matrix::Identity(6, 6);
    A(0, 3) = cfg.dt;
    A(1, 4) = cfg.dt;
    A(2, 5) = cfg.dt;

    // --- No control input -----------------------------------------
    Matrix B;

    // --- Measurement matrix (3x6): observe position only ----------
    Matrix H = Matrix::Zero(3, 6);
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;
    H(2, 2) = 1.0;

    // --- Process noise: small; we trust the model -----------------
    Matrix Q = Matrix::Identity(6, 6) * 1e-4;

    // --- Measurement noise: independent, same variance on each axis
    Matrix R = Matrix::Identity(3, 3) * (cfg.measStdDev * cfg.measStdDev);

    // --- Initial covariance ---------------------------------------
    Matrix P0 = Matrix::Identity(6, 6) * 1.0;

    // --- Initial state guess: correct position, WRONG velocity ----
    Vector x0 = Vector::Zero(6);

    return kalmancore::KalmanFilter(A, B, H, Q, R, P0, x0);
}

// ------------------------------------------------------------
// Entry point
// ------------------------------------------------------------

int main()
{
    const SimulationConfig cfg;

    kalmancore::KalmanFilter kf = ConstantVelocity3DKF(cfg);

    std::mt19937 rng(cfg.rngSeed);
    std::normal_distribution<double> noise(0.0, cfg.measStdDev);

    std::cout << "k,true_x,true_y,true_z,"
                 "meas_x,meas_y,meas_z,"
                 "est_x,est_y,est_z,"
                 "est_vx,est_vy,est_vz\n";
    std::cout << std::fixed << std::setprecision(6);

    for (int k = 0; k < cfg.numSteps; ++k)
    {
        // --- Ground truth -----------------------------------------
        const double trueX = cfg.trueX0 + cfg.trueVx * cfg.dt * k;
        const double trueY = cfg.trueY0 + cfg.trueVy * cfg.dt * k;
        const double trueZ = cfg.trueZ0 + cfg.trueVz * cfg.dt * k;

        // --- Simulated noisy measurement (independent per axis) ---
        const double measX = trueX + noise(rng);
        const double measY = trueY + noise(rng);
        const double measZ = trueZ + noise(rng);

        // --- Filter step ------------------------------------------
        kf.predict();

        kalmancore::Vector z(3);
        z << measX, measY, measZ;
        kf.update(z);

        // --- Log --------------------------------------------------
        const auto& state = kf.getState();
        const double estX  = state(0);
        const double estY  = state(1);
        const double estZ  = state(2);
        const double estVx = state(3);
        const double estVy = state(4);
        const double estVz = state(5);

        std::cout << k     << ','
                  << trueX << ',' << trueY << ',' << trueZ << ','
                  << measX << ',' << measY << ',' << measZ << ','
                  << estX  << ',' << estY  << ',' << estZ  << ','
                  << estVx << ',' << estVy << ',' << estVz << '\n';
    }

    return EXIT_SUCCESS;
}