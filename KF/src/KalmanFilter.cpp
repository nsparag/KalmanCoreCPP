
// ============================================================
// KalmanCoreCPP
// ------------------------------------------------------------
// File     : KalmanFilter.cpp
// Purpose  : Implementation of the Linear Kalman Filter.
// ============================================================


#include <kalmancore/KalmanFilter.hpp>
#include <stdexcept>
#include <sstream>

namespace kalmancore
{

// ------------------------------------------------------------
// Constructor
// ------------------------------------------------------------

KalmanFilter::KalmanFilter(const Matrix& A, const Matrix& B, const Matrix& H,
                           const Matrix& Q, const Matrix& R, const Matrix& P0, const Vector& x0)
    : A_(A), B_(B), H_(H), Q_(Q), R_(R), x_(x0), P_(P0), has_control_input_(B.size() != 0)
{
    // Validate dimensions
    if (A_.rows() != A_.cols()) {
        throw std::invalid_argument("State transition matrix A must be square.");
    }
    if (B_.size() != 0 && B_.rows() != A_.rows()) {
        throw std::invalid_argument("Control input matrix B must have the same number of rows as A.");
    }
    if (H_.cols() != A_.rows()) {
        throw std::invalid_argument("Measurement matrix H must have the same number of columns as A.");
    }
    if (Q_.rows() != Q_.cols() || Q_.rows() != A_.rows()) {
        throw std::invalid_argument("Process noise covariance matrix Q must be square and match the size of A.");
    }
    if (R_.rows() != R_.cols() || R_.rows() != H_.rows()) {
        throw std::invalid_argument("Measurement noise covariance matrix R must be square and match the number of rows in H.");
    }
    if (P_.rows() != P_.cols() || P_.rows() != A_.rows()) {
        throw std::invalid_argument("Initial state covariance matrix P0 must be square and match the size of A.");
    }
    if (x_.size() != A_.rows()) {
        throw std::invalid_argument("Initial state estimate vector x0 must match the size of A.");
    }

    // Initialize identity matrix for covariance update
    I_ = Matrix::Identity(A_.rows(), A_.cols());
}

KalmanFilter::KalmanFilter(const Matrix& A, const Matrix& H,
                           const Matrix& Q, const Matrix& R, const Matrix& P0, const Vector& x0)
    : KalmanFilter(A, Matrix(), H, Q, R, P0, x0)
{
}

// ------------------------------------------------------------
// Prediction step (time update)
// ------------------------------------------------------------

void KalmanFilter::predict()
{
    std::lock_guard<std::mutex> lock(mutex_);

    // Prediction step without control input
    x_ = A_ * x_;
    P_ = A_ * P_ * A_.transpose() + Q_;
}

void KalmanFilter::predict(const Vector& control_input)
{
    std::lock_guard<std::mutex> lock(mutex_);

    // Prediction step with control input
    if (!has_control_input_) {
        throw std::invalid_argument("Control input matrix B is not defined.");
    }
    if (control_input.size() != B_.cols()) {
        throw std::invalid_argument("Control input vector has incompatible size.");
    }

    x_ = A_ * x_ + B_ * control_input;
    P_ = A_ * P_ * A_.transpose() + Q_;
}


// ------------------------------------------------------------
// Update step (measurement correction)
// ------------------------------------------------------------

void KalmanFilter::update(const Vector& measurement)
{
    std::lock_guard<std::mutex> lock(mutex_);

    if (measurement.size() != H_.rows()) {
        throw std::invalid_argument("Measurement vector has incompatible size.");
    }

    // Compute the innovation (measurement residual)
    Vector y = measurement - H_ * x_;

    // Compute the innovation covariance
    Matrix S = H_ * P_ * H_.transpose() + R_;

    // Compute the Kalman Gain using LDLT instead of an explicit inverse.
    Matrix K = P_ * H_.transpose() * S.ldlt().solve(Matrix::Identity(S.rows(), S.cols()));

    // Update the state estimate and covariance using the numerically robust Joseph form.
    x_ = x_ + K * y;
    Matrix I_KH = I_ - K * H_;
    P_ = I_KH * P_ * I_KH.transpose() + K * R_ * K.transpose();
}

//  ------------------------------------------------------------
// Getters
// ------------------------------------------------------------

Vector KalmanFilter::getState() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return x_;
}

Matrix KalmanFilter::getCovariance() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return P_;
}

Eigen::Index KalmanFilter::getStateDimension() const noexcept
{
    std::lock_guard<std::mutex> lock(mutex_);
    return x_.size();
}

Eigen::Index KalmanFilter::getMeasurementDimension() const noexcept
{
    std::lock_guard<std::mutex> lock(mutex_);
    return H_.rows();
}

bool KalmanFilter::hasControlInput() const noexcept
{
    std::lock_guard<std::mutex> lock(mutex_);
    return has_control_input_;
}

} // namespace kalmancore