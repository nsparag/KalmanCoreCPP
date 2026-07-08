# KalmanCoreCPP API Reference

This document describes the public API exposed by the KalmanCoreCPP library.

## Namespace

All public API types live in the `kalmancore` namespace.

## Core Type Aliases

- `kalmancore::Matrix` — alias for `Eigen::MatrixXd`
- `kalmancore::Vector` — alias for `Eigen::VectorXd`

These aliases are defined in `common/include/kalmancore/Types.hpp`.

## Class: `kalmancore::KalmanFilter`

The `KalmanFilter` class implements a linear discrete-time Kalman Filter for systems described by:

```text
$$
x_k = A x_{k-1} + B u_k + w_k
z_k = H x_k + v_k
$$
```

where `w_k` and `v_k` are process and measurement noise with covariance matrices `Q` and `R`, respectively.

### Constructors

```
KalmanFilter(const Matrix& A, const Matrix& B, const Matrix& H,
                 const Matrix& Q, const Matrix& R,
                 const Matrix& P0, const Vector& x0)`
```

- `A`: state transition matrix (`n x n`)
- `B`: control input matrix (`n x m`)
- `H`: measurement matrix (`p x n`)
- `Q`: process noise covariance (`n x n`)
- `R`: measurement noise covariance (`p x p`)
- `P0`: initial state covariance (`n x n`)
- `x0`: initial state vector (`n`)

```
KalmanFilter(const Matrix& A, const Matrix& H,
                 const Matrix& Q, const Matrix& R,
                 const Matrix& P0, const Vector& x0)`
```

- This constructor is for models without control input.
- It is equivalent to passing an empty `B` matrix.

### Constructor validation

The constructor performs the following checks and throws `std::invalid_argument` on failure:

- `A` must be square.
- `B`, if defined, must have the same number of rows as `A`.
- `H` must have the same number of columns as `A`.
- `Q` must be square and the same size as `A`.
- `R` must be square and have the same number of rows as `H`.
- `P0` must be square and the same size as `A`.
- `x0` must have the same length as the state dimension.

### Public methods

#### `void predict()`

- Performs the prediction step without a control input.
- Updates the internal state `x` and covariance `P`.

#### `void predict(const Vector& control_input)`

- Performs the prediction step with a control input.
- Requires the filter to have been configured with a control matrix `B`.
- Validates that `control_input` has the correct dimension.

#### `void update(const Vector& measurement)`

- Performs the measurement update.
- Requires the measurement vector to match the measurement dimension `p`.

#### `Vector getState() const`

- Returns a copy of the current state estimate.
- This call is thread-safe.

#### `Matrix getCovariance() const`

- Returns a copy of the current state covariance.
- This call is thread-safe.

#### `Eigen::Index getStateDimension() const noexcept`

- Returns the number of state variables `n`.

#### `Eigen::Index getMeasurementDimension() const noexcept`

- Returns the number of measurements `p`.

#### `bool hasControlInput() const noexcept`

- Returns `true` if the filter was configured with a control input matrix `B`.

### Thread safety

- `KalmanFilter` is now thread-safe for concurrent public-method calls on the same instance.
- Internal state updates and reads are protected by `std::mutex`.

### Numerical stability

- The filter computes the Kalman gain using LDLT solving instead of an explicit matrix inverse.
- The covariance update uses the Joseph form to preserve symmetry and positive semidefiniteness.

## Example usage

```cpp
#include <kalmancore/KalmanFilter.hpp>

using kalmancore::KalmanFilter;
using kalmancore::Matrix;
using kalmancore::Vector;

Matrix A(2, 2);
A << 1.0, 1.0,
     0.0, 1.0;

Matrix H(1, 2);
H << 1.0, 0.0;

Matrix Q = Matrix::Identity(2, 2) * 1e-4;
Matrix R(1, 1);
R << 0.25;
Matrix P0 = Matrix::Identity(2, 2);
Vector x0(2);
x0 << 0.0, 1.0;

KalmanFilter kf(A, H, Q, R, P0, x0);

kf.predict();
Vector z(1);
z << 0.5;
kf.update(z);
Vector x = kf.getState();
Matrix P = kf.getCovariance();
```
