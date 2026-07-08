
// ============================================================
// KalmanCoreCPP
// ------------------------------------------------------------
// File     : KalmanFilter.hpp
// Purpose  : Public interface of the Linear Kalman Filter.
// ===========================================================

#pragma once

#include <kalmancore/Types.hpp>
#include <mutex>

namespace kalmancore
{


/**
 * @brief Linear Kalman Filter for discrete-time linear systems.
 *
 * Implements the standard discrete-time Kalman Filter equations for
 * systems of the form:
 *
 *     x_k = A * x_{k-1} + B * u_k + w_k,     w_k ~ N(0, Q)
 *     z_k = H * x_k + v_k,                   v_k ~ N(0, R)
 *
 * The filter maintains an internal state estimate and its covariance,
 * updated via successive calls to predict() and update().
 *
 * Design notes:
 *  - The class is fully constructed after the constructor returns.
 *    No separate init() call is required.
 *  - System matrices (A, B, H, Q, R) are fixed for the lifetime of the
 *    filter. Time-varying systems will be supported via a separate API.
 *  - All matrix/vector dimensions are validated at construction. An
 *    invalid configuration throws std::invalid_argument.
 *
 * Thread safety:
 *  - This class is NOT thread-safe. External synchronization is required
 *    if a single instance is accessed from multiple threads.
 */


class KalmanFilter
{
public:
    /**
     * @brief Constructs a Kalman Filter with the specified system matrices.
     *
     * @param A State transition matrix. (n x n)
     * @param B Control input matrix. (n x m)
     * @param H Measurement matrix. (p x n)
     * @param Q Process noise covariance matrix. (n x n)
     * @param R Measurement noise covariance matrix. (p x p)
     * @param P0 Initial state covariance matrix. (n x n)
     * @param x0 Initial state estimate vector. (n x 1)
     *
     * @throws std::invalid_argument if any of the matrices have incompatible dimensions.
     */
    KalmanFilter(const Matrix& A, const Matrix& B, const Matrix& H,
                 const Matrix& Q, const Matrix& R, const Matrix& P0, const Vector& x0);

    /**
     * @brief Constructs a Kalman Filter without a control input.
     *
     * @param A State transition matrix. (n x n)
     * @param H Measurement matrix. (p x n)
     * @param Q Process noise covariance matrix. (n x n)
     * @param R Measurement noise covariance matrix. (p x p)
     * @param P0 Initial state covariance matrix. (n x n)
     * @param x0 Initial state estimate vector. (n x 1)
     *
     * @throws std::invalid_argument if any of the matrices have incompatible dimensions.
     */
    KalmanFilter(const Matrix& A, const Matrix& H,
                 const Matrix& Q, const Matrix& R, const Matrix& P0, const Vector& x0);

    /**
     * @brief Performs the prediction step of the Kalman filter.
     *
     * Updates the internal state estimate and covariance based on the
     * system dynamics and process noise.
     * 
     * @throws std::invalid_argument if u has an incompatible size,
     *         or if the filter was configured without a B matrix.
     */
    void predict();
    void predict(const Vector& control_input);

    /**
     * @brief Performs the update step of the Kalman filter with a new measurement.
     *
     * @param measurement The new measurement vector to incorporate into the state estimate.
     */
    void update(const Vector& measurement);

    /**
     * @brief Gets the current state estimate.
     *
     * @return A copy of the current state estimate vector.
     */
    Vector getState() const;

    /**
     * @brief Gets the current state covariance estimate.
     *
     * @return A copy of the current state covariance matrix.
     */
    Matrix getCovariance() const;

    /**
     * @brief Gets the dimension of the state vector.
     *
     * @return The number of elements in the state vector.
     */

    Eigen::Index getStateDimension() const noexcept;

    /**
     * @brief Gets the dimension of the measurement vector.
     *
     * @return The number of elements in the measurement vector.
     */

    Eigen::Index getMeasurementDimension() const noexcept;

    /**
     * @brief Returns whether this filter is configured with a control input.
     */
    bool hasControlInput() const noexcept;

private:
    Matrix A_;  // State transition matrix
    Matrix B_;  // Control input matrix
    Matrix H_;  // Measurement matrix
    Matrix Q_;  // Process noise covariance
    Matrix R_;  // Measurement noise covariance
    Vector x_;  // Current state estimate
    Matrix P_;  // Current state covariance estimate
    Matrix I_;  // Identity matrix for covariance update
    bool has_control_input_ = false;
    mutable std::mutex mutex_;
};

} // namespace kalmancore