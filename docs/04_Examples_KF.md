# Examples

KalmanCoreCPP ships with three progressively richer examples that
demonstrate how the linear Kalman Filter behaves in real tracking
scenarios. Each example simulates a moving object, generates noisy
measurements, and estimates both **observed** and **unobserved** state
components using the same underlying `KalmanFilter` class.

All examples share the same structure so the differences are purely
physical — the code style, filter API, and output format stay consistent
as dimensionality grows.

---

## Overview

| Example        | State size | Measurement size | Scenario                            |
|----------------|:----------:|:----------------:|-------------------------------------|
| `example_1d`   |      2     |         1        | 1D constant-velocity tracking       |
| `example_2d`   |      4     |         2        | 2D constant-velocity tracking       |
| `example_3d`   |      6     |         3        | 3D constant-velocity tracking       |

Each example:

- Simulates an object moving at constant velocity.
- Generates position measurements corrupted by Gaussian noise.
- Initializes the filter with the **wrong** velocity guess (all zeros),
  so convergence is observable.
- Emits a CSV log to `stdout` for later analysis or plotting.
- Uses a fixed random seed for full reproducibility.

---

## 1. `example_1d` — 1D Constant-Velocity Tracking

### Scenario

An object moves along a single axis at constant velocity. A noisy
position sensor reports one value per timestep. Velocity is never
measured directly.

- **State**: `[position, velocity]ᵀ`
- **Measurement**: `[position]`
- **True initial state**: position = 0 m, velocity = 1 m/s
- **Measurement noise**: σ = 0.5 m
- **Duration**: 50 steps at Δt = 1 s

### What It Demonstrates

- **Denoising**: the filter's position estimate is smoother and closer
  to truth than the raw noisy measurements.
- **Inferring unobserved states**: velocity is recovered even though
  only position is measured.
- **Convergence from a wrong initial guess**: the filter starts with
  velocity = 0 and learns the true value from position dynamics.

### Run

```bash
./scripts/run.sh 1d
./scripts/run.sh 1d --save trajectory_1d.csv
````

### CSV Format

```text
k,true_pos,meas_pos,est_pos,est_vel
```

| Column     | Meaning                                 |
| ---------- | --------------------------------------- |
| `k`        | Timestep index                          |
| `true_pos` | Ground-truth position                   |
| `meas_pos` | Noisy sensor reading                    |
| `est_pos`  | Filter's position estimate              |
| `est_vel`  | Filter's velocity estimate (unobserved) |

### What to Look For

* `est_pos` follows `true_pos` closely, while `meas_pos` scatters around
  both.
* `est_vel` starts at 0 and converges to ≈ 1.0 within roughly 10 steps.

***

## 2. `example_2d` — 2D Constant-Velocity Tracking

### Scenario

An object moves on a plane at constant velocity. A noisy (x, y) position
sensor reports two values per timestep. Neither velocity component is
measured directly.

* **State**: `[x, y, vₓ, v_y]ᵀ`
* **Measurement**: `[x, y]`
* **True initial state**: `(0, 0)`, velocity = `(1.0, 0.5)` m/s
* **Measurement noise**: σ = 0.5 m per axis (independent)
* **Duration**: 100 steps at Δt = 1 s

### What It Demonstrates

* All 1D properties, generalized to a 2D plane.
* **Independent handling of orthogonal axes**: the filter recovers both
  `vₓ` and `v_y` without any per-axis special casing in user code.
* **Same library, richer physics**: the `KalmanFilter` class stays
  unchanged — only the matrix dimensions grow.

### Run

```bash
./scripts/run.sh 2d
./scripts/run.sh 2d --save trajectory_2d.csv
```

### CSV Format

```text
k,true_x,true_y,meas_x,meas_y,est_x,est_y,est_vx,est_vy
```

| Column             | Meaning                    |
| ------------------ | -------------------------- |
| `k`                | Timestep index             |
| `true_x`, `true_y` | Ground-truth position      |
| `meas_x`, `meas_y` | Noisy sensor readings      |
| `est_x`, `est_y`   | Filter's position estimate |
| `est_vx`, `est_vy` | Filter's velocity estimate |

### What to Look For

* The `(est_x, est_y)` trajectory is a clean straight line despite the
  scattered noisy measurements.
* `est_vx` and `est_vy` converge to `1.0` and `0.5` respectively.

***

## 3. `example_3d` — 3D Constant-Velocity Tracking

### Scenario

An object moves through 3D space at constant velocity. A noisy
(x, y, z) position sensor reports three values per timestep. None of
the three velocity components is measured directly.

* **State**: `[x, y, z, vₓ, v_y, v_z]ᵀ`
* **Measurement**: `[x, y, z]`
* **True initial state**: `(0, 0, 0)`, velocity = `(1.0, 0.5, 0.25)` m/s
* **Measurement noise**: σ = 0.5 m per axis (independent)
* **Duration**: 100 steps at Δt = 1 s

### What It Demonstrates

* The same class scales cleanly to a 6-dimensional state without any
  changes to the library.
* Slower-moving axes (like `v_z = 0.25`) are still recovered — proving
  the filter is not tuned for a specific velocity magnitude.
* Relevance to real 3D tracking problems: drones, aerospace targets,
  radar, indoor positioning.

### Run

```bash
./scripts/run.sh 3d
./scripts/run.sh 3d --save trajectory_3d.csv
```

### CSV Format

```text
k,true_x,true_y,true_z,meas_x,meas_y,meas_z,est_x,est_y,est_z,est_vx,est_vy,est_vz
```

| Column                       | Meaning                    |
| ---------------------------- | -------------------------- |
| `k`                          | Timestep index             |
| `true_x`, `true_y`, `true_z` | Ground-truth position      |
| `meas_x`, `meas_y`, `meas_z` | Noisy sensor readings      |
| `est_x`, `est_y`, `est_z`    | Filter's position estimate |
| `est_vx`, `est_vy`, `est_vz` | Filter's velocity estimate |

### What to Look For

* Position estimates form a smooth 3D line through the noisy
  measurement cloud.
* All three velocity estimates converge to their true values, with the
  smallest (`v_z = 0.25`) taking slightly longer than the largest.

***

## Real-Data Example: KITTI Vehicle Tracking

Beyond the three synthetic demos, the library includes a real-data case
study tracking a vehicle on the KITTI benchmark. See
docs/05_KITTI_Case_Study.md for the full analysis, including the
process-noise tuning trade-off and RMSE results.

Run it with:

```bash
./scripts/run.sh kitti --save trajectory_kitti.csv
python3 tools/plot_trajectory.py trajectory_kitti.csv


***

## Reproducibility

Every example uses a fixed random seed (`std::mt19937(42)`), so running
the same example twice produces byte-identical output. This makes CSV
diffs a valid regression check.

To experiment with different noise realizations, change the `rngSeed`
field in the example's `SimulationConfig` struct and rebuild.

***

## Verifying the Examples

The examples are backed by dedicated scenario tests
(`test_example_1d_scenario`, `test_example_2d_scenario`,
`test_example_3d_scenario`) that verify:

* Position estimates converge to truth.
* Velocity estimates converge to truth.
* Filter RMSE is smaller than raw measurement RMSE.
* Covariance shrinks as measurements accumulate.
* Output is reproducible with the same seed.
* Convergence holds across multiple seeds.

Run the full test suite with:

```bash
./scripts/test.sh
```

***

## Visualization

The `tools/` directory contains Python scripts that turn the CSV output
into plots:

```bash
./scripts/run.sh 1d --save trajectory_1d.csv
python3 tools/plot_trajectory.py trajectory_1d.csv
```

Python dependencies: `matplotlib`, `pandas`. Install via
`pip install matplotlib pandas`.

***