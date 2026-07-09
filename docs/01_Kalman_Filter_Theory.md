# Kalman Filter Theory

Complete theoretical foundation for the Linear Kalman Filter implemented in
KalmanCoreCPP. This document derives the filter from first principles, explains
each equation, and connects the theory to the code.

---

## Table of Contents

- Introduction
- Problem Statement
- State-Space Representation
- The Two-Phase Cycle
- The Predict Phase
- The Update Phase
- Understanding the Kalman Gain
- Numerical Stability: The Joseph Form
- Filter Tuning: Q and R
- Observability
- Convergence Properties
- Summary
- Further Reading

---

## Introduction

The Kalman Filter is a recursive Bayesian estimator that fuses:

- **A dynamic model** describing how a system evolves
- **Noisy measurements** providing indirect information about the state

to produce the **optimal estimate** of the system's true state, given the
assumptions of linear dynamics, Gaussian noise, and known noise statistics.

It was published by Rudolf E. Kálmán in 1960 and famously used for spacecraft
navigation on the Apollo missions. Six decades later, it remains the foundation
of state estimation in aerospace, automotive, robotics, finance, and beyond.

### What Makes It Special

Three properties elevated the Kalman Filter to industrial ubiquity:

1. **Optimality** — under its assumptions, no other estimator produces a
   smaller mean-square error
2. **Recursiveness** — each step uses only the previous estimate, not the full
   measurement history (constant memory, constant time per step)
3. **Uncertainty quantification** — the filter maintains not just an estimate,
   but a covariance describing its confidence

The last point is what separates a Kalman Filter from simple smoothing: it
tells you **how much to trust its own output**.

---

## Problem Statement

Consider a physical system whose state at time k is described by a vector:

$$x\_k ∈ ℝⁿ$$

Examples of state vectors:

| System | State |
|---|---|
| Falling object | `[height, vertical velocity]` |
| Car on highway | `[position, velocity, acceleration]` |
| Drone in 3D | `[x, y, z, vx, vy, vz]` |
| Robot arm | `[joint angles, joint velocities]` |

The state evolves in time according to a physical law we can model
approximately. At each time step, sensors provide noisy measurements that
depend on the state.

**The estimation problem:** given all measurements up to time k, produce the
best possible estimate of x_k.

The Kalman Filter solves this exactly when the system is linear and the noise
is Gaussian.

---

## State-Space Representation

The Kalman Filter operates on systems in **discrete-time linear state-space
form**.

### Process Model

The state at time k+1 is a linear function of the state at time k, plus
process noise:

$$x\_{k+1} = A · x\_k + w\_k$$


Where:
- **A** is the n×n state transition matrix (system dynamics)
- **$w_k$** is process noise, assumed Gaussian: $w_k \sim N(0, Q)$
- **Q** is the n×n process noise covariance matrix


The process noise $w_k$ captures everything the model doesn't perfectly
predict: unmodeled dynamics, external disturbances, discretization errors.

### Measurement Model

The measurement at time k is a linear function of the state, plus measurement
noise:


$$z\_k = H · x\_k + v\_k$$

Where:
- **$z_k$** is the m×1 measurement vector
- **H** is the m×n measurement matrix (how state maps to sensor output)
- **$v_k$** is measurement noise, Gaussian: $v_k \sim N(0, R)$
- **R** is the m×m measurement noise covariance matrix

The measurement noise $v_k$ represents sensor imperfections: thermal noise,
quantization, calibration errors.

### Example: 1D Constant Velocity Tracking


State:

$$x_k = \begin{bmatrix} \text{position}_k \\ \text{velocity}_k \end{bmatrix}$$


State transition (with time step dt):

$$A = \begin{bmatrix} 1 & dt \\ 0 & 1 \end{bmatrix}$$

Measurement (observing position only):


$$H = \begin{bmatrix} 1 & 0 \end{bmatrix}$$


This is the exact model used by example\_1d in KalmanCoreCPP.


### Key Assumptions

The Kalman Filter is optimal only when:

1. **Linearity** — both process and measurement models are linear
2. **Gaussian noise** — $w_k$ and $v_k$ are drawn from Gaussian distributions
3. **Zero-mean noise** — both $w_k$ and $v_k$ have mean zero
4. **Independence** — process noise, measurement noise, and initial state are
   mutually independent
5. **Known statistics** — Q, R, and the initial state distribution are known

When any assumption is violated, the filter is no longer optimal but often
still works well. When linearity is lost, the Extended Kalman Filter (EKF)
takes over — see `docs/02_Extended_Kalman_Filter_Theory.md`.

---

## The Two-Phase Cycle

At each time step, the Kalman Filter performs two operations:

```
    ┌─────────────┐
    │   PREDICT   │
    │  (a priori) │
    └──────┬──────┘
           │
           ▼
    ┌─────────────┐
    │   UPDATE    │
    │ (a posterior)│
    └──────┬──────┘
           │
           ▼
     (next cycle)
```

**Predict** propagates the state forward in time using the process model,
increasing uncertainty. This gives the "a priori" estimate — what we expect
before seeing the new measurement.

**Update** fuses the new measurement with the prediction using Bayes' rule,
decreasing uncertainty. This gives the "a posteriori" estimate — what we
believe after seeing the measurement.

### Notation Convention

Throughout this document:


| Symbol | Meaning |
|---|---|
| $\hat{x}^-_k$ | State estimate after predict (before measurement) |
| $\hat{x}^+_k$ | State estimate after update (after measurement) |
| $P^-_k$ | Covariance after predict |
| $P^+_k$ | Covariance after update |


The superscripts `⁻` and `⁺` distinguish the two phases at the same time
step.

---

## The Predict Phase

The predict phase propagates the state estimate and its uncertainty forward
by one time step, using only the process model.

### State Prediction

Applying the linear dynamics to the current estimate:

$$x̂⁻\_{k+1} = A · x̂⁺\_k$$

This is deterministic — no measurement, no noise. Just the model saying
"where we expect to be next."

### Covariance Prediction

The uncertainty propagates through the dynamics too, but process noise is
added:

$$P⁻\_{k+1} = A · P⁺\_k · Aᵀ + Q$$

The first term $$A P A^T$$ propagates the existing uncertainty through the
dynamics. The second term $Q$ adds new uncertainty due to modeling error.

Key insight: **prediction always increases uncertainty** (Q is positive
semi-definite). Without measurements, the filter becomes less and less
confident about its state.

### Derivation Sketch

The state prediction comes from taking expectations:

$$\mathbb{E}[x_{k+1} \mid z_1, \dots, z_k] = A \cdot \mathbb{E}[x_k \mid z_1, \dots, z_k] = A \cdot \hat{x}^+_k$$


Because $w_k$ has zero mean, it contributes nothing.

The covariance prediction comes from computing:

$$\mathbb{E}[(x_{k+1} - \hat{x}^-_{k+1})(x_{k+1} - \hat{x}^-_{k+1})^T]$$

which after algebra yields $$A P^+_k A^T + Q$$

### In Code

The prediction phase in `KalmanFilter::predict()`:

```cpp
void KalmanFilter::predict()
{
    x_ = A_ * x_;
    P_ = A_ * P_ * A_.transpose() + Q_;

    if (symmetrize_)
    {
        symmetrize();
    }
}
````

Direct translation of the mathematics. The optional symmetrization ensures P
remains exactly symmetric despite floating-point rounding.

***

## The Update Phase

The update phase incorporates a new measurement to refine the state estimate.
This is where Bayes' rule enters.

### Step 1: Compute the Innovation

The innovation (also called residual) is the difference between what we
measured and what we predicted:

$$\tilde{y}_k = z_k - H \hat{x}^-_k$$

This measures how "surprising" the measurement is. If the filter is
well-tuned:

* ỹ should have mean zero over time
* ỹ should have covariance S (defined next)
* Large innovations indicate model mismatch or outliers

### Step 2: Compute the Innovation Covariance

The uncertainty of the innovation combines state uncertainty and measurement
noise:

$$S_k = H P^-_k H^T + R$$

This tells us how much variation to expect in the innovation, given our
current confidence and sensor noise.

### Step 3: Compute the Kalman Gain

The Kalman gain balances trust between the prediction and the measurement:

$$K_k = P^-_k H^T S^{-1}_k$$

K has dimensions n×m. Each column tells us how much a component of the
measurement should influence each component of the state.

### Step 4: Update the State

Apply the correction weighted by the Kalman gain:

$$\hat{x}^+_k = \hat{x}^-_k + K_k \tilde{y}_k$$

If the innovation is zero, the state is unchanged. If the innovation is
non-zero, the state moves toward the measurement, with distance determined by
K.

### Step 5: Update the Covariance

Two mathematically equivalent forms — see the next section.

Standard form:

$$P^+_k = (I - K_k H) P^-_k$$

Joseph form (numerically robust):

$$P^+_k = (I - K_k H) P^-_k (I - K_k H)^T + K_k R K_k^T$$

Key insight: **update always decreases uncertainty** (or leaves it unchanged
if K = 0). Measurements always help.

### In Code

The update phase in `KalmanFilter::update()`:

```cpp
void KalmanFilter::update(const Eigen::VectorXd& z)
{
    y_ = z - H_ * x_;                                  // innovation
    Eigen::MatrixXd S = H_ * P_ * H_.transpose() + R_; // innovation covariance
    K_ = P_ * H_.transpose() * S.inverse();            // Kalman gain
    x_ = x_ + K_ * y_;                                 // state update

    if (update_method_ == CovarianceUpdate::Joseph)
    {
        applyJosephUpdate();
    }
    else
    {
        applyStandardUpdate();
    }

    if (symmetrize_)
    {
        symmetrize();
    }
}
```

Direct translation of the five equations above.

***

## Understanding the Kalman Gain

The Kalman gain `K` is the heart of the filter. It answers: **how much should
we trust the new measurement versus our prediction?**

### Extreme Cases

Consider two limiting behaviors:

**Case 1: Measurement is perfect (R → 0)**

$$
\begin{aligned}
K &= P H^T (H P H^T + 0)^{-1} \approx H^{-1} \quad \text{(when } H \text{ is invertible)} \\
\\
\hat{x}^+ &= \hat{x}^- + K(z - H\hat{x}^-) \\
&= \hat{x}^- + H^{-1}z - \hat{x}^- \\
&= H^{-1}z
\end{aligned}
$$


The filter completely trusts the measurement. The state becomes whatever the
measurement says.

**Case 2: Measurement is useless (R → ∞)**

$$
\begin{aligned}
K &\rightarrow 0 \\
\\
\hat{x}^+ &= \hat{x}^- + 0 \cdot \tilde{y} \\
&= \hat{x}^-
\end{aligned}
$$


The filter completely ignores the measurement. The state is left at the
prediction.

### The Balancing Act

For intermediate cases, K balances between prediction confidence (P) and
measurement confidence (R):

* Large P, small R → trust measurement more (K large)
* Small P, large R → trust prediction more (K small)
* Equal P and R → 50/50 blend

### Time Evolution of K

For a well-behaved system, K evolves as follows:

1. Initially (with high P₀): K is large — filter grabs measurements aggressively
2. Middle stage: K decreases as P shrinks
3. Steady state: K stabilizes at a value determined by A, H, Q, R

You can watch this by plotting $est_vel$ in KalmanCoreCPP examples — the
convergence pattern reflects K evolving over time.

***

## Numerical Stability: The Joseph Form

Both covariance update forms produce the same result in exact arithmetic. In
floating-point, they behave very differently.

### The Standard Form

$$P^+ = (I - KH) P^-$$

Compact, elegant, mathematically correct. Requires only one matrix
multiplication.

**Problem:** it assumes K is exactly optimal. Any error in K compounds through
this multiplication, and small asymmetries in P grow over iterations. On
long-running filters, P can:

* Lose symmetry
* Develop negative eigenvalues
* Cause the filter to diverge catastrophically

### The Joseph Form

$$P^+ = (I - KH) P^- (I - KH)^T + KRK^T$$

Both terms are symmetric and positive semi-definite by construction. The sum
is guaranteed to remain symmetric and positive semi-definite regardless of
rounding errors in K.

**Cost:** roughly 2× more matrix operations than Standard form.

**Benefit:** guaranteed numerical stability over millions of iterations.

### Empirical Verification

KalmanCoreCPP includes 10,000-iteration tests
(`test_JosephForm.cpp`) that verify:

* Symmetry drift stays below 1e-12 (Joseph)
* Minimum eigenvalue remains positive (Joseph)

These properties are required for aerospace-grade estimation and are why
Joseph form is the default in KalmanCoreCPP.

### Why This Matters in Practice

At NASA JPL, Boeing, and every serious estimation shop, the rule is: **always
use Joseph form in production**. The Standard form is a textbook shortcut, not
a deployment strategy.

For a deeper discussion, see `docs/05_Design_Decisions.md`.

***

## Filter Tuning: Q and R

The matrices A and H are usually determined by physics. But Q and R are
**tuning parameters** — choosing them well is 90% of Kalman Filter engineering
in real projects.

### The Q Matrix (Process Noise)

Q represents how much you trust your motion model.

**Small Q** — filter believes the model strongly:

* Estimates are smooth
* Filter responds slowly to real changes
* Risk: filter lags behind rapid maneuvers

**Large Q** — filter treats model as unreliable:

* Estimates track measurements closely
* Filter responds quickly to changes
* Risk: estimates become noisy

### The R Matrix (Measurement Noise)

R represents how much you trust your sensor.

**Small R** — filter believes measurements strongly:

* Estimates are pulled toward each measurement
* Filter responds to sensor spikes
* Risk: noise in output

**Large R** — filter distrusts measurements:

* Estimates rely more on the model
* Filter smooths heavily
* Risk: slow response to real changes

### The Q/R Ratio

What actually matters is the **relative magnitude** of Q and R. Multiplying
both by the same constant doesn't change filter behavior.

The engineer's job is to find the ratio that:

* Rejects noise (large R relative to Q)
* Tracks true changes (large Q relative to R)

There's always a trade-off. This is why filter tuning is an art, and why
Monte Carlo simulation (like our example programs) is essential for validation.

### Practical Tuning Advice

1. Start with `R = σ²_sensor · I`, where σ is the sensor's spec sheet noise
2. Start with `Q` small (\~0.01 × diagonal of P₀ / num\_steps)
3. Run the filter, plot innovation
4. If innovation has structure or bias → increase Q
5. If innovation is too large → increase R
6. Iterate until innovation looks like white noise with variance ≈ S

For a rigorous tuning procedure, see `docs/07_Test_Strategy.md`.

***

## Observability

Not every state can be estimated from every measurement. The concept of
observability tells you in advance whether your filter can succeed.

### Definition

The pair `(A, H)` is **observable** if the observability matrix:

$$\mathcal{O} = \begin{bmatrix} H \\ HA \\ HA^2 \\ \vdots \\ HA^{n-1} \end{bmatrix}$$

has full rank (rank n).

### Practical Meaning

If `(A, H)` is observable:

* The filter can eventually estimate all n states
* Uncertainty in each state will bounded from above
* Convergence is guaranteed for well-behaved Q and R

If `(A, H)` is not observable:

* Some linear combination of states cannot be inferred
* Uncertainty in those combinations grows without bound
* Filter will not converge on unobservable states

### Example: Position + Velocity from Position

Take the 1D constant-velocity model:

$$
\begin{aligned}
A = \begin{bmatrix} 1 & dt \\ 0 & 1 \end{bmatrix} \quad &\text{and} \quad H = \begin{bmatrix} 1 & 0 \end{bmatrix} \\
\\
\mathcal{O} = \begin{bmatrix} H \\ HA \end{bmatrix} &= \begin{bmatrix} 1 & 0 \\ 1 & dt \end{bmatrix}
\end{aligned}
$$


Rank is 2 (full). So position AND velocity are observable from position
measurements alone. This is why our 1D example can recover velocity — the
math guarantees it.

### Example: When Observability Fails

Consider observing only the sum of two positions:

$$
\begin{aligned}
H = \begin{bmatrix} 1 & 1 \end{bmatrix} \quad &\text{and} \quad A = I = \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix} \\
\\
\mathcal{O} = \begin{bmatrix} H \\ HA \end{bmatrix} &= \begin{bmatrix} 1 & 1 \\ 1 & 1 \end{bmatrix} \quad \text{(since } HA = \begin{bmatrix} 1 & 1 \end{bmatrix} I = \begin{bmatrix} 1 & 1 \end{bmatrix}\text{)}
\end{aligned}
$$


Rank is 1. We can estimate `x1 + x2` but never `x1` or `x2` individually.

This is why observability analysis is essential before designing a KF.

***

## Convergence Properties

Under mild assumptions, the Kalman Filter has beautiful convergence
properties.

### Bounded Covariance

If the system is observable and the noise covariances Q and R are bounded,
then P⁺ converges to a steady-state value P\_∞ regardless of the initial
covariance P₀.

This means:

* The initial guess for P₀ doesn't affect long-term behavior
* Filter uncertainty stabilizes after a transient period
* Steady-state K becomes constant

### Steady-State Kalman Gain

The steady-state Kalman gain $K_∞$ is the solution to a Discrete Algebraic
Riccati Equation (DARE). For simple systems, closed-form solutions exist.

Many industrial applications precompute $K\_∞$ offline and use it as a **constant
gain**, avoiding the per-cycle matrix inversion entirely. This is called a
**steady-state Kalman Filter** and runs 5-10× faster than the full recursive
version.

### Error Bounds

For an observable system, the state estimation error has bounded variance:

$$\mathbb{E}[(x - \hat{x})^2] \le \text{trace}(P_\infty)$$

This gives a **provable guarantee** on filter performance — a property that
distinguishes Kalman filtering from ad-hoc smoothing methods.

***

## Summary

The Kalman Filter is a recursive estimator for linear-Gaussian systems that:

1. Represents state as a Gaussian distribution: $x \sim \mathcal{N}(\hat{x}, P)$
2. Propagates this distribution through linear dynamics: $\hat{x}^-_{k} = A \hat{x}^+_{k-1}$, $P^- = A P^+ A^T + Q$
3. Fuses measurements using Bayes' rule: $\hat{x}^+ = \hat{x}^- + K(z - H\hat{x}^-)$, $P^+ = \left(I - KH\right) P^-$

4. Optimally balances model and measurement via the Kalman gain K

Under its assumptions, no other estimator can do better in a mean-square-error
sense.

### The Two Equations to Memorize

If you remember nothing else, remember these two:

Predict:
$$
\begin{aligned}
\hat{x}^- &= A \hat{x}^+ \\
P^- &= A P^+ A^T + Q
\end{aligned}
$$


Update:
$$
\begin{aligned}
\tilde{y} &= z - H \hat{x}^- \\
S &= H P^- H^T + R \\
K &= P^- H^T S^{-1} \\
\hat{x}^+ &= \hat{x}^- + K \tilde{y} \\
P^+ &= (I - KH) P^-
\end{aligned}
$$


Everything else in the theory is either a derivation or a numerical
consideration.

### From Theory to Code

Every line of `KalmanFilter.cpp` implements one of these equations directly.
The theory-code correspondence is line-by-line, which is why the file is
under 120 lines — the mathematics is short and clean.

***

## Further Reading

### Classic Books

* **Kalman & Bucy (1961)** — the original derivation paper
* **Gelb, "Applied Optimal Estimation" (1974)** — the definitive practical
  reference
* **Grewal & Andrews, "Kalman Filtering: Theory and Practice" (2015)** —
  comprehensive modern treatment
* **Simon, "Optimal State Estimation" (2006)** — clear pedagogical style

### Landmark Applications

* Apollo Program navigation (1969) — the first industrial deployment
* GPS receivers (1978-present) — one KF per satellite
* Autonomous vehicles (2010-present) — sensor fusion at massive scale

***

*Every serious estimator engineer eventually returns to these five equations.
They are the foundation on which decades of aerospace, robotics, and
autonomous systems have been built.*