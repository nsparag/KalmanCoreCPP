# Mathematical Background

Linear algebra, probability, and statistics primer for understanding the
Kalman Filter and its variants. Covers only the specific tools needed to work
with KalmanCoreCPP.

This document is not a substitute for a formal course — it's a **targeted
review** of the concepts you'll actually use. If you already know linear
algebra and probability well, skim the section headings and move to
`docs/01_Kalman_Filter_Theory.md`.

---

## Table of Contents

- Linear Algebra
  - Vectors
  - Matrices
  - Matrix Operations
  - Special Matrices
  - Matrix Inversion
  - Positive Definiteness
- Probability
  - Random Variables
  - Expectation and Variance
  - The Gaussian Distribution
- Multivariate Probability
  - Random Vectors
  - Mean Vector and Covariance Matrix
  - The Multivariate Gaussian
- Estimation Theory
  - The Estimation Problem
  - Bayesian Inference
  - Minimum Mean-Square Error (MMSE)
- System Dynamics
  - Discrete-Time State Space
  - Linearity
  - Observability
- Numerical Considerations
  - Floating Point Basics
  - Condition Numbers
  - Symmetric Positive Semi-Definite Matrices in Practice
- Notation Reference
- Further Reading

---

## Linear Algebra

Everything in the Kalman Filter is expressed in matrix-vector form. This
section covers the specific operations you'll encounter.

### Vectors

A vector is an ordered list of numbers. In KalmanCoreCPP, all vectors are
column vectors (n×1 matrices) of type `Eigen::VectorXd`.

```

x = \[x₁]
\[x₂]
\[⋮ ]
\[xₙ]

```

**Dimension** — the number of entries. A 2D state vector has dimension 2:

```

x = \[position ]  ← dimension 2
\[velocity ]

```

**Transpose** — flips a column vector into a row vector, denoted `xᵀ`:

```

x = \[1]      xᵀ = \[1  2  3]
\[2]
\[3]

```

**Norm** — the "length" of a vector:

```

‖x‖ = √(x₁² + x₂² + ... + xₙ²)

````

Useful for computing error magnitudes:

```cpp
Eigen::VectorXd error = truth - estimate;
double error_magnitude = error.norm();
````

### Matrices

A matrix is a rectangular array of numbers. In KalmanCoreCPP, we use
`Eigen::MatrixXd` for m×n matrices.

```
A = [a₁₁  a₁₂  ⋯  a₁ₙ]
    [a₂₁  a₂₂  ⋯  a₂ₙ]
    [ ⋮    ⋮   ⋱   ⋮ ]
    [aₘ₁  aₘ₂  ⋯  aₘₙ]
```

**Dimensions** — rows × columns. A 4×2 matrix has 4 rows and 2 columns.

**Transpose** — swaps rows and columns:

```
A = [1  2  3]      Aᵀ = [1  4]
    [4  5  6]           [2  5]
                        [3  6]
```

If A is m×n, Aᵀ is n×m.

### Matrix Operations

Only three operations matter for the KF: addition, multiplication, and
inversion.

#### Addition

Two matrices of the same size add element-wise:

```
[1  2]   [5  6]     [6   8]
[3  4] + [7  8]  =  [10  12]
```

#### Multiplication

For matrices `A` (m×n) and `B` (n×p), the product `AB` is m×p:

```
(AB)ᵢⱼ = Σₖ Aᵢₖ · Bₖⱼ
```

**Critical rule:** the inner dimensions must match. If A is 2×3 and B is 3×4,
then AB is 2×4. But BA is undefined because the inner dimensions don't match.

```
A · B  ≠  B · A     (in general)
```

Matrix multiplication is **not commutative**. Order matters.

**Associativity:**

```
(AB)C = A(BC)
```

This lets you factor expressions when convenient.

#### Multiplication by a Vector

An m×n matrix times an n×1 vector produces an m×1 vector:

```
A · x  →  Ax
```

This is the fundamental operation of the KF. Every predict and update step is
a sequence of these multiplications.

#### Matrix-Vector Rewrite

The state prediction `x⁻ = A · x⁺` in expanded form (for n=2):

```
x⁻ = [a₁₁·x₁ + a₁₂·x₂]
     [a₂₁·x₁ + a₂₂·x₂]
```

For the constant-velocity model with dt=1:

```
x⁻ = [1·x₁ + 1·x₂]   [x₁ + x₂]   [new_position]
     [0·x₁ + 1·x₂] = [   x₂  ] = [   velocity ]
```

Position moves forward by velocity. Velocity is unchanged. The matrix
encodes physics.

### Special Matrices

#### Identity Matrix

The identity matrix `I` (or `Iₙ`) is n×n with 1s on the diagonal and 0s
elsewhere:

```
I = [1  0]      I₃ = [1  0  0]
    [0  1]           [0  1  0]
                     [0  0  1]
```

**Key property:** `A · I = I · A = A` for any A. It's the matrix equivalent
of 1.

In Eigen:

```cpp
Eigen::MatrixXd I = Eigen::MatrixXd::Identity(n, n);
```

#### Diagonal Matrix

A diagonal matrix has non-zero entries only on the diagonal:

```
D = [d₁  0   0]
    [0   d₂  0]
    [0   0   d₃]
```

Multiplying `Dx` scales each component of x independently. Diagonal matrices
show up everywhere in KF setup, particularly in Q and R:

```cpp
Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(n, n) * 0.01;
// Q is diagonal with 0.01 on each diagonal entry
```

#### Symmetric Matrix

A matrix S is symmetric if `S = Sᵀ`. Equivalently, `Sᵢⱼ = Sⱼᵢ`.

```
S = [1  2  3]      Sᵢⱼ = Sⱼᵢ
    [2  4  5]
    [3  5  6]
```

**Covariance matrices are always symmetric.** This is a mathematical fact,
not just a convention. `P`, `Q`, `R`, and `S` (innovation covariance) must
all be symmetric.

If your P loses symmetry over iterations, something is numerically broken.
KalmanCoreCPP's symmetrization option enforces this explicitly.

### Matrix Inversion

The inverse of a square matrix A (if it exists) satisfies:

```
A · A⁻¹ = A⁻¹ · A = I
```

An inverse exists if and only if A is **non-singular** (equivalently, has
non-zero determinant, equivalently, has full rank).

For our purposes, the inverse appears in the Kalman gain computation:

```
K = P · Hᵀ · S⁻¹
```

Where S is the innovation covariance. S is symmetric positive definite if
the filter is well-tuned — this guarantees S⁻¹ exists.

**Practical note:** actual matrix inversion is expensive (O(n³)) and
numerically fragile. In Eigen:

```cpp
K = P * H.transpose() * S.inverse();
```

Eigen uses LU decomposition internally, which is more stable than computing
S⁻¹ explicitly for larger matrices.

For KF-sized matrices (n ≤ 20), this is not a performance concern.

### Positive Definiteness

A symmetric matrix M is:

* **Positive definite** if `xᵀ · M · x > 0` for all non-zero x
* **Positive semi-definite** if `xᵀ · M · x ≥ 0` for all x

Equivalently, all eigenvalues are strictly positive (PD) or non-negative
(PSD).

**Why this matters:** covariance matrices must be positive semi-definite.
This encodes the physical requirement that variance is non-negative.

If your P drifts to have negative eigenvalues, the filter has failed. This
is why the Joseph form update matters — it guarantees P remains PSD by
construction.

**Test in code:**

```cpp
Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(P);
double min_eig = solver.eigenvalues().minCoeff();
bool is_psd = (min_eig >= 0.0);
```

KalmanCoreCPP's `test_JosephForm.cpp` uses exactly this check to validate
10,000-iteration stability.

***

## Probability

The Kalman Filter treats state as a random variable. This section covers the
probability concepts you need.

### Random Variables

A random variable X is a quantity whose value is uncertain. In KF context:
"the true position" is a random variable because we don't know it exactly.

**Probability Density Function (PDF)** — for continuous random variables,
p(x) describes how "likely" different values are.

```
∫ p(x) dx = 1     (probabilities sum to 1)
```

### Expectation and Variance

**Expected value** (mean) — the "average" value of X:

```
E[X] = ∫ x · p(x) dx
```

Often denoted μ.

**Variance** — the spread of X around its mean:

```
Var[X] = E[(X - μ)²]
```

Often denoted σ². The standard deviation σ is `√Var[X]`, in the same units
as X.

**Practical intuition:**

* Mean = "best estimate"
* Variance = "how uncertain the estimate is"

The Kalman Filter maintains both simultaneously.

### The Gaussian Distribution

The Gaussian (normal) distribution is defined by:

```
p(x) = (1 / √(2πσ²)) · exp(-(x - μ)² / (2σ²))
```

Fully specified by two parameters:

* μ (mean)
* σ² (variance)

Written as `X ~ N(μ, σ²)`.

**Why Gaussian?** Three reasons:

1. **Central Limit Theorem** — sums of many independent effects tend toward
   Gaussian, regardless of original distributions
2. **Analytical convenience** — linear transformations preserve Gaussianity
3. **Bayesian tractability** — Gaussian priors + linear updates = Gaussian
   posteriors

These three properties together are what enable the Kalman Filter to work
in closed form.

**Key properties:**

* 68% of samples fall within μ ± σ
* 95% within μ ± 2σ
* 99.7% within μ ± 3σ

This "3σ rule" is often used for outlier detection.

**Linear transformations preserve Gaussianity:**

If `X ~ N(μ, σ²)` and `Y = aX + b`, then `Y ~ N(aμ + b, a²σ²)`.

This is why linear dynamics + Gaussian noise → Gaussian state distribution.
It's the mathematical backbone of the KF's closed-form solution.

***

## Multivariate Probability

Real systems have multiple state variables. We need the multi-dimensional
versions of these concepts.

### Random Vectors

A random vector X = \[X₁, X₂, ..., Xₙ]ᵀ is a vector of random variables. Its
distribution is characterized by a **joint** PDF.

Example — 2D state:

```
X = [position ]
    [velocity ]
```

Both entries are random variables. Their joint distribution captures not
only individual uncertainties but also their **correlation**.

### Mean Vector and Covariance Matrix

**Mean vector** — component-wise expected values:

```
μ = E[X] = [E[X₁]]
          [E[X₂]]
          [ ⋮   ]
          [E[Xₙ]]
```

**Covariance matrix** — captures variances and covariances:

```
P = E[(X - μ)(X - μ)ᵀ]

Pᵢⱼ = Cov(Xᵢ, Xⱼ)
```

For n = 2:

```
P = [Var(X₁)      Cov(X₁, X₂)]
    [Cov(X₁, X₂)  Var(X₂)    ]
```

**Interpretation:**

* Diagonal entries: variance of each state component
* Off-diagonal entries: how components correlate

**Correlation coefficient:**

```
ρ(Xᵢ, Xⱼ) = Cov(Xᵢ, Xⱼ) / (σᵢ · σⱼ)
```

Bounded between -1 and +1. Zero means uncorrelated.

**Properties of P:**

* Always symmetric
* Always positive semi-definite
* Diagonal entries are non-negative (variances)

These are the invariants the KF must maintain. Losing any of them means the
filter has diverged.

### The Multivariate Gaussian

The n-dimensional Gaussian is:

```
p(x) = 1/√((2π)ⁿ · det(P)) · exp(-½ · (x - μ)ᵀ · P⁻¹ · (x - μ))
```

Fully specified by:

* Mean vector μ (n×1)
* Covariance matrix P (n×n)

Written as `X ~ N(μ, P)`.

**The KF is a Gaussian-preserving operation.** It starts with a Gaussian
state estimate and applies:

* Linear transformation (predict): preserves Gaussianity
* Bayesian update with Gaussian measurement (update): preserves Gaussianity

Result: the state estimate remains Gaussian forever. All the filter needs to
track is the mean (best estimate) and the covariance (uncertainty). This is
why the whole recursion works with just x and P.

**Level sets** of a multivariate Gaussian are **ellipsoids**. In 2D, they're
ellipses. When you plot `P` in KF debugging, you're often looking at these
ellipses — how they orient tells you which state combinations are certain
vs uncertain.

***

## Estimation Theory

The Kalman Filter is one specific solution to a general problem. This
section frames that problem.

### The Estimation Problem

Given:

* A model of how a system evolves
* A sequence of noisy measurements

Find: the best guess for the current (or past, or future) state.

Formally, given measurements `z₁, z₂, ..., z_k`, find:

```
x̂ = f(z₁, z₂, ..., z_k)     that minimizes some error criterion
```

The choice of error criterion determines the type of estimator.

### Bayesian Inference

Bayes' rule tells us how to update beliefs based on evidence:

```
p(state | measurement) = p(measurement | state) · p(state) / p(measurement)
```

For KF-like problems:

* **Prior** `p(state)` — what we believe before seeing the measurement
* **Likelihood** `p(measurement | state)` — how measurements depend on state
* **Posterior** `p(state | measurement)` — updated belief after evidence

**Key fact:** if the prior is Gaussian and the likelihood is Gaussian, then
the posterior is also Gaussian, and we can compute it in closed form. This
is what the KF's update step does.

The KF is Bayesian inference specialized to the linear-Gaussian case.

### Minimum Mean-Square Error (MMSE)

The MMSE estimator minimizes:

```
E[(x - x̂)ᵀ · (x - x̂)]
```

This is the expected squared error between truth and estimate.

**Theorem:** the MMSE estimate is the conditional mean `E[x | z₁, ..., z_k]`.

For Gaussian problems, this conditional mean has a closed-form solution —
and that solution is exactly the Kalman Filter.

**The Kalman Filter is not just a good estimator. Under its assumptions, it
is the optimal estimator.** No other formula produces smaller mean-square
error. This is a theorem, not an approximation.

***

## System Dynamics

The KF operates on **dynamical systems** — systems that evolve over time.

### Discrete-Time State Space

A discrete-time linear state-space model has the form:

```
x_{k+1} = A · x_k + B · u_k + w_k     (process)
z_k     = H · x_k          + v_k      (measurement)
```

Where:

* x\_k — state at time k
* u\_k — control input (optional)
* w\_k — process noise
* z\_k — measurement
* v\_k — measurement noise

KalmanCoreCPP omits the `B · u_k` term (assumes no controlled input) for
simplicity. Adding it is a one-line change if needed.

### Linearity

A function f is **linear** if:

```
f(αx + βy) = α·f(x) + β·f(y)     for all α, β, x, y
```

The KF requires:

* The state transition A is a matrix (linear in x)
* The measurement matrix H is a matrix (linear in x)

**When linearity fails:** many real systems have nonlinear dynamics (e.g.,
robot orientation, radar range-bearing). For these, the Extended Kalman
Filter (EKF) linearizes around the current estimate — see
`docs/02_Extended_Kalman_Filter_Theory.md`.

### Observability

A pair `(A, H)` is **observable** if you can recover the initial state x₀
from a sequence of measurements.

**Formal test:** the observability matrix

```
O = [H     ]
    [H·A   ]
    [H·A²  ]
    [ ⋮    ]
    [H·Aⁿ⁻¹]
```

has full column rank (rank n).

**Practical meaning:**

* **Observable** — KF can eventually estimate all states with bounded error
* **Not observable** — some state components can never be determined

Before designing a KF for a new problem, check observability. If you can't
observe your state from your measurements, no filter will save you.

***

## Numerical Considerations

The theory assumes perfect arithmetic. Real computers use floating-point,
which introduces subtle issues.

### Floating Point Basics

`double` (64-bit float) has about 16 significant decimal digits of
precision. Small errors accumulate:

```
1.0 + 1e-16 == 1.0       (in double precision)
```

Over thousands of KF iterations, tiny rounding errors compound. This is why
numerical stability matters for long-running filters.

### Condition Numbers

The **condition number** of a matrix measures how sensitive the inverse is
to small perturbations:

```
cond(A) = ‖A‖ · ‖A⁻¹‖
```

* cond(A) ≈ 1 → well-conditioned, inverse is stable
* cond(A) → ∞ → ill-conditioned, inverse amplifies errors

For KF matrices:

* If S becomes ill-conditioned, K becomes noisy
* If P becomes ill-conditioned, both predict and update misbehave

Regularization (adding small multiples of I to Q and R) can prevent
ill-conditioning. This is a routine tuning step.

### Symmetric Positive Semi-Definite Matrices in Practice

For a covariance matrix P to be valid:

1. Symmetric: `P = Pᵀ`
2. Positive semi-definite: `xᵀ · P · x ≥ 0`

Both properties can be lost due to floating-point errors:

* Symmetry is lost after even one matrix multiplication
* PSD can be lost after \~thousands of iterations

**KalmanCoreCPP defenses:**

1. Joseph form update — guarantees PSD by construction
2. Explicit symmetrization: `P = (P + Pᵀ) / 2` after every update
3. 10,000-iteration tests verify both properties hold

These defenses are enabled by default. Disabling them (via
`setCovarianceUpdateMethod(Standard)` and `setSymmetrizationEnabled(false)`)
is offered for benchmarking, but should never be done in production.

***

## Notation Reference

Consistent notation used throughout KalmanCoreCPP documentation:

| Symbol | Meaning                           | Dimension |
| ------ | --------------------------------- | --------- |
| n      | State dimension                   | scalar    |
| m      | Measurement dimension             | scalar    |
| x, x̂  | State vector, state estimate      | n×1       |
| P      | State covariance                  | n×n       |
| A      | State transition matrix           | n×n       |
| Q      | Process noise covariance          | n×n       |
| z      | Measurement                       | m×1       |
| H      | Measurement matrix                | m×n       |
| R      | Measurement noise covariance      | m×m       |
| ỹ      | Innovation (measurement residual) | m×1       |
| S      | Innovation covariance             | m×m       |
| K      | Kalman gain                       | n×m       |
| I      | Identity matrix                   | n×n       |
| w      | Process noise                     | n×1       |
| v      | Measurement noise                 | m×1       |

**Superscripts:**

* `⁻` — before update (a priori), e.g., x̂⁻ is the predicted state
* `⁺` — after update (a posteriori), e.g., x̂⁺ is the corrected state

**Subscripts:**

* `k` — discrete time index (0, 1, 2, ...)

**Sample text:**

> "After predict, we have `x̂⁻_k = A · x̂⁺_{k-1}`. After update, `x̂⁺_k = x̂⁻_k + K_k · ỹ_k`."

***

## Further Reading

### In This Repository

| Document                                   | Topic                              |
| ------------------------------------------ | ---------------------------------- |
| `docs/01_Kalman_Filter_Theory.md`          | Full KF derivation using this math |
| `docs/02_Extended_Kalman_Filter_Theory.md` | Extension to nonlinear systems     |
| `docs/09_References.md`                    | Books, papers, external courses    |

### Books for Deeper Study

**Linear Algebra:**

* Strang, "Linear Algebra and Its Applications"
* Trefethen & Bau, "Numerical Linear Algebra" (for numerical concerns)

**Probability:**

* Bertsekas & Tsitsiklis, "Introduction to Probability"
* Papoulis, "Probability, Random Variables and Stochastic Processes"

**Estimation Theory:**

* Kay, "Fundamentals of Statistical Signal Processing" (Vol. 1: Estimation Theory)
* Gelb, "Applied Optimal Estimation" — the classic

### Online Resources

* 3Blue1Brown's "Essence of Linear Algebra" — visual intuition
* MIT OpenCourseWare 18.06 (Linear Algebra) — Strang's lectures
* Coursera "State Estimation and Localization for Self-Driving Cars" —
  applied KF/EKF/UKF

***

*Mathematics is the language of estimation. The Kalman Filter is a poem in
that language — short, precise, and remarkably deep.*