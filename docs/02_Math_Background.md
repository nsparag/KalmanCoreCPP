# Mathematical Background

Linear algebra, probability, and statistics primer for understanding the
Kalman Filter and its variants. This document covers the specific tools
needed to work with KalmanCoreCPP.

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
column vectors ($n \times 1$ matrices) of type `Eigen::VectorXd`.

$$
\mathbf{x} = \begin{bmatrix}
x_1 \\
x_2 \\
\vdots \\
x_n
\end{bmatrix}
$$

**Dimension** — the number of entries. A 2D state vector has dimension 2:

$$
\mathbf{x} = \begin{bmatrix}
\text{position} \\
\text{velocity}
\end{bmatrix}
$$

**Transpose** — flips a column vector into a row vector, denoted $\mathbf{x}^\top$:

$$
\mathbf{x} = \begin{bmatrix} 1 \\ 2 \\ 3 \end{bmatrix},
\qquad
\mathbf{x}^\top = \begin{bmatrix} 1 & 2 & 3 \end{bmatrix}
$$

**Norm** — the "length" of a vector:

$$
\|\mathbf{x}\| = \sqrt{x_1^2 + x_2^2 + \cdots + x_n^2}
$$

Useful for computing error magnitude:

```cpp
Eigen::VectorXd error = truth - estimate;
double error_magnitude = error.norm();
```

### Matrices

A matrix is a rectangular array of numbers. In KalmanCoreCPP we use
`Eigen::MatrixXd` for $m \times n$ matrices.

$$
A = \begin{bmatrix}
a_{11} & a_{12} & \cdots & a_{1n} \\
a_{21} & a_{22} & \cdots & a_{2n} \\
\vdots & \vdots & \ddots & \vdots \\
a_{m1} & a_{m2} & \cdots & a_{mn}
\end{bmatrix}
$$

**Dimensions** — rows × columns. A $4 \times 2$ matrix has 4 rows and 2 columns.

**Transpose** — swaps rows and columns:

$$
A = \begin{bmatrix} 1 & 2 & 3 \\ 4 & 5 & 6 \end{bmatrix},
\qquad
A^\top = \begin{bmatrix} 1 & 4 \\ 2 & 5 \\ 3 & 6 \end{bmatrix}
$$

If $A$ is $m \times n$, then $A^\top$ is $n \times m$.

### Matrix Operations

Only three operations matter for the KF: addition, multiplication, and
inversion.

#### Addition

Two matrices of the same size add element-wise:

$$
\begin{bmatrix} 1 & 2 \\ 3 & 4 \end{bmatrix}
+
\begin{bmatrix} 5 & 6 \\ 7 & 8 \end{bmatrix}
=
\begin{bmatrix} 6 & 8 \\ 10 & 12 \end{bmatrix}
$$

#### Multiplication

For matrices $A$ ($m \times n$) and $B$ ($n \times p$), the product $AB$ is $m \times p$:

$$
(AB)_{ij} = \sum_k A_{ik} B_{kj}
$$

The inner dimensions must match. If $A$ is $2 \times 3$ and $B$ is $3 \times 4$, then
$AB$ is $2 \times 4$. But $BA$ is undefined because the inner dimensions
don't match.

$$
AB \neq BA \quad \text{(in general)}
$$

Matrix multiplication is **not commutative**. Order matters.

**Associativity:**

$$
(AB)C = A(BC)
$$

This allows factoring of expression order when useful.

#### Multiplication by a Vector

An $m \times n$ matrix times an $n \times 1$ vector produces an $m \times 1$ vector:

$$
A\mathbf{x}
$$

This is the fundamental operation of the KF. Every predict and update step is
a sequence of these multiplications.

#### Matrix-Vector Rewrite

The state prediction $\mathbf{x}^- = A\mathbf{x}^+$ in expanded form (for $n = 2$):

$$
\mathbf{x}^- = \begin{bmatrix}
a_{11}x_1 + a_{12}x_2 \\
a_{21}x_1 + a_{22}x_2
\end{bmatrix}
$$

For the constant-velocity model with $\Delta t = 1$:

$$
\mathbf{x}^- = \begin{bmatrix}
1\cdot x_1 + 1\cdot x_2 \\
0\cdot x_1 + 1\cdot x_2
\end{bmatrix}
=
\begin{bmatrix} x_1 + x_2 \\ x_2 \end{bmatrix}
$$

Position moves forward by velocity. Velocity is unchanged.

### Special Matrices

#### Identity Matrix

The identity matrix $I$ (or $I_n$) is $n \times n$ with 1s on the diagonal and 0s
elsewhere:

$$
I = \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix},
\qquad
I_3 = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

**Key property:** $AI = IA = A$ for any compatible matrix $A$.

In Eigen:

```cpp
Eigen::MatrixXd I = Eigen::MatrixXd::Identity(n, n);
```

#### Diagonal Matrix

A diagonal matrix has non-zero entries only on the diagonal:

$$
D = \begin{bmatrix} d_1 & 0 & 0 \\ 0 & d_2 & 0 \\ 0 & 0 & d_3 \end{bmatrix}
$$

Multiplying $D\mathbf{x}$ scales each component of $\mathbf{x}$ independently. Diagonal
matrices show up everywhere in KF setup, particularly in $Q$ and $R$.

```cpp
Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(n, n) * 0.01;
// Q is diagonal with 0.01 on each diagonal entry
```

#### Symmetric Matrix

A matrix $S$ is symmetric if $S = S^\top$. Equivalently, $S_{ij} = S_{ji}$.

$$
S = \begin{bmatrix} 1 & 2 & 3 \\ 2 & 4 & 5 \\ 3 & 5 & 6 \end{bmatrix}
$$

**Covariance matrices are always symmetric.** This is a mathematical fact,
not a convention. $P$, $Q$, $R$, and $S$ (innovation covariance) should all
be symmetric.

If $P$ loses symmetry over iterations, something is numerically broken.
KalmanCoreCPP's symmetrization option enforces this explicitly.

### Matrix Inversion

The inverse of a square matrix $A$ (if it exists) satisfies:

$$
AA^{-1} = A^{-1}A = I
$$

An inverse exists if and only if $A$ is nonsingular (equivalently has
non-zero determinant and full rank).

The Kalman gain uses this inverse:

$$
K = P H^\top S^{-1}
$$

Where $S$ is the innovation covariance. If $S$ is symmetric positive
definite, then $S^{-1}$ exists.

**Practical note:** explicit matrix inversion is expensive ($O(n^3)$) and
numerically fragile. In Eigen:

```cpp
K = P * H.transpose() * S.inverse();
```

Eigen uses a stable decomposition internally, which is better than
computing $S^{-1}$ directly.

For KF-sized matrices ($n \le 20$), this is usually fine.

### Positive Definiteness

A symmetric matrix $M$ is:

* **Positive definite** if $\mathbf{x}^\top M \mathbf{x} > 0$ for all non-zero $\mathbf{x}$.
* **Positive semi-definite** if $\mathbf{x}^\top M \mathbf{x} \ge 0$ for all $\mathbf{x}$.

Equivalently, all eigenvalues are strictly positive (PD) or non-negative
(PSD).

**Why this matters:** covariance matrices must be positive semi-definite.
This encodes the physical requirement that variance is non-negative.

If $P$ drifts to have negative eigenvalues, the filter has failed. The
Joseph form update helps keep $P$ PSD by construction.

**Test in code:**

```cpp
Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(P);
double min_eig = solver.eigenvalues().minCoeff();
bool is_psd = (min_eig >= 0.0);
```

KalmanCoreCPP's `test_JosephForm.cpp` uses this check for long-term
stability.

***

## Probability

The Kalman Filter treats the state as a random variable. This section covers
the probability concepts you need.

### Random Variables

A random variable $X$ is a quantity whose value is uncertain. In KF context,
"the true position" is a random variable because we don't know it exactly.

**Probability Density Function (PDF)** — for continuous random variables,
$p(x)$ describes how likely different values are.

$$
\int p(x)\,dx = 1
$$

### Expectation and Variance

**Expected value** (mean) — the average value of $X$:

$$
E[X] = \int x\,p(x)\,dx
$$

Often denoted $\mu$.

**Variance** — the spread of $X$ around its mean:

$$
\mathrm{Var}[X] = E[(X-\mu)^2]
$$

Often denoted $\sigma^2$. The standard deviation $\sigma$ is
$\sqrt{\mathrm{Var}[X]}$, in the same units as $X$.

**Practical intuition:**

* Mean = best estimate
* Variance = how uncertain the estimate is

The Kalman Filter maintains both simultaneously.

### The Gaussian Distribution

The Gaussian (normal) distribution is defined by:

$$
p(x) = \frac{1}{\sqrt{2\pi\sigma^2}}\exp\left(-\frac{(x-\mu)^2}{2\sigma^2}\right)
$$

Fully specified by two parameters:

* $\mu$ (mean)
* $\sigma^2$ (variance)

Written as $X \sim \mathcal{N}(\mu, \sigma^2)$.

**Why Gaussian?** Three reasons:

1. **Central Limit Theorem** — sums of many independent effects tend toward
   Gaussian.
2. **Analytical convenience** — linear transformations preserve Gaussianity.
3. **Bayesian tractability** — Gaussian priors and linear updates yield
   Gaussian posteriors.

These properties enable the Kalman Filter to work in closed form.

**Key properties:**

* 68% of samples fall within $\mu \pm \sigma$
* 95% within $\mu \pm 2\sigma$
* 99.7% within $\mu \pm 3\sigma$

This is the common "3 sigma" rule.

**Linear transformations preserve Gaussianity:**

If $X \sim \mathcal{N}(\mu, \sigma^2)$ and $Y = aX + b$, then
$Y \sim \mathcal{N}(a\mu + b, a^2\sigma^2)$.

This is why linear dynamics plus Gaussian noise produce a Gaussian state
distribution.

***

## Multivariate Probability

Real systems have multiple state variables. We need the multi-dimensional
versions of these concepts.

### Random Vectors

A random vector $\mathbf{X} = \begin{bmatrix} X_1 & X_2 & \cdots & X_n \end{bmatrix}^\top$ is a vector of random variables.
Its distribution is characterized by a **joint** PDF.

Example — 2D state:

$$
\mathbf{X} = \begin{bmatrix}
\text{position} \\
\text{velocity}
\end{bmatrix}
$$

Both entries are random variables. Their joint distribution captures not
only individual uncertainties but also their correlation.

### Mean Vector and Covariance Matrix

**Mean vector** — component-wise expected values:

$$
\mu = E[\mathbf{X}] = \begin{bmatrix} E[X_1] \\ E[X_2] \\ \vdots \\ E[X_n] \end{bmatrix}
$$

**Covariance matrix** — captures variances and covariances:

$$
P = E\left[(\mathbf{X} - \mu)(\mathbf{X} - \mu)^\top\right]
$$

with

$$
P_{ij} = \mathrm{Cov}(X_i, X_j)
$$

For $n = 2$:

$$
P = \begin{bmatrix}
\mathrm{Var}(X_1) & \mathrm{Cov}(X_1, X_2) \\
\mathrm{Cov}(X_1, X_2) & \mathrm{Var}(X_2)
\end{bmatrix}
$$

**Interpretation:**

* Diagonal entries: variance of each state component.
* Off-diagonal entries: how components correlate.

**Correlation coefficient:**

$$
\rho(X_i, X_j) = \frac{\mathrm{Cov}(X_i, X_j)}{\sigma_i\sigma_j}
$$

Bounded between $-1$ and $+1$. Zero means uncorrelated.

**Properties of $P$:**

* Always symmetric.
* Always positive semi-definite.
* Diagonal entries are non-negative.

These invariants are what the KF must preserve.

### The Multivariate Gaussian

The $n$-dimensional Gaussian is:

$$
p(\mathbf{x}) = \frac{1}{\sqrt{(2\pi)^n\det(P)}}\exp\left(-\tfrac{1}{2}(\mathbf{x}-\mu)^\top P^{-1}(\mathbf{x}-\mu)\right)
$$

Fully specified by:

* Mean vector $\mu$ ($n \times 1$)
* Covariance matrix $P$ ($n \times n$)

Written as $\mathbf{X} \sim \mathcal{N}(\mu, P)$.

**The KF is a Gaussian-preserving operation.** It starts with a Gaussian
estimate and applies:

* Linear prediction: preserves Gaussianity.
* Bayesian update with Gaussian measurement: preserves Gaussianity.

Result: the state estimate remains Gaussian. The filter only needs to track
mean $\mathbf{x}$ and covariance $P$.

**Level sets** of a multivariate Gaussian are ellipsoids. In 2D, they are
ellipses. The shape of $P$ shows which combinations of state variables are
more or less certain.

***

## Estimation Theory

The Kalman Filter is one specific solution to a general estimation problem.
This section frames that problem.

### The Estimation Problem

Given:

* A model of how a system evolves.
* A sequence of noisy measurements.

Find the best guess for the current (or past, or future) state.

Formally, given measurements $z_1, z_2, \ldots, z_k$, find:

$$
\hat{x} = f(z_1, z_2, \ldots, z_k)
$$

that minimizes some error criterion.
