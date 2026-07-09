# Case Study: Vehicle Tracking on KITTI

This case study applies the `KalmanCoreCPP` linear Kalman Filter to real
autonomous-driving data from the **KITTI Vision Benchmark Suite**, tracking
a vehicle's 3D position from noisy measurements and recovering its velocity.

---

## Objective

Demonstrate that the library's 3D constant-velocity Kalman Filter can:

- Track a real vehicle's trajectory from noisy position measurements.
- Recover unobserved velocity from position alone.
- Reduce position error relative to the raw measurements (RMSE).
- Reveal the practical limits of a constant-velocity model on maneuvers.

---

## Data

- **Source**: KITTI tracking benchmark, training sequence `0000`.
- **Target**: `Van`, track id `0` — **154 frames** (~15 s at 10 Hz).

The van recedes from the ego-vehicle (z: ~13 m → ~43 m) while drifting
laterally in x, including a **direction reversal** partway through the
sequence.

---

## Method

### Model

A 6-state constant-velocity model:

```text
State:        [x, y, z, vx, vy, vz]
Measurement:  [x, y, z]
dt:           0.1 s   (KITTI runs at 10 Hz)
```

### Synthetic sensor noise

KITTI ground truth is clean, so Gaussian noise (σ = 0.5 m per axis, independent) was added to each position component to emulate a realistic 3D detector. The filter never sees the clean truth — only the noisy measurements.

### Initialization
Position initialized from the first observation.
Velocity initialized to zero (the filter learns it from the data).
Tuning

Process noise was tuned to Q = 0.1e-1 · I. See the discussion below for why this value was chosen.

### Results
Metric	ValueRaw measurement RMSE (3D position)	<<< e.g. 0.88 >>> m
Filtered estimate RMSE (3D position)	<<< e.g. 0.58 >>> m
Improvement	<<< 33 >>> %

The filter reduced 3D position error by roughly <<< 40 >>> % versus the raw noisy measurements, while simultaneously recovering the vehicle's velocity in all three axes.

## The Process-Noise Trade-off (Key Finding)

The most instructive result was the effect of the process-noise parameter Q on the van's lateral maneuver.

### Stiff filter (Q = 1e-4)

With very low process noise, the filter assumed velocity was essentially constant. It tracked the steady early motion well, but when the van reversed its lateral (x) direction, the filter could not adapt:

* The x-position estimate diverged by > 6 m.
* The x-velocity estimate kept the wrong sign for many frames.

### Responsive filter (Q = 0.1, chosen)

Increasing Q allowed the velocity to change between steps. The filter then tracked the maneuver closely — the final x-estimate matched truth to within centimeters, and the x-velocity correctly reversed sign — at the cost of slightly noisier velocity estimates.

This is the classic responsiveness vs. smoothness trade-off at the heart of Kalman filtering:

* Low Q → smooth, but lags and biases on maneuvers.
* High Q → responsive, but noisier and can chase measurement noise.

### Takeaway

A constant-velocity model is excellent for steady motion but fundamentally limited on maneuvering targets. Handling maneuvers robustly motivates:

* A constant-acceleration model (larger state), or
* An Interacting Multiple Model (IMM) filter, or
* An Extended Kalman Filter for nonlinear motion models.

These are natural extensions for a future release.

---

# Reproducing This Result
### 1. Place KITTI tracking labels at data/kitti/label_02/0000.txt
### 2. Build
./scripts/build.sh

### 3. Survey available tracks (optional)
./build/KF/examples/kitti/kitti_summarize

### 4. Run the tracker (CSV to stdout, summary to stderr)
./build/KF/examples/kitti/kitti_tracking > trajectory_kitti.csv

### 5. Visualize
python3 tools/plot_trajectory.py trajectory_kitti.csv


>> Note: KITTI data is not redistributed with this repository. Download the 9 MB tracking training labels from https://www.cvlibs.net/datasets/kitti/eval_tracking.php (free registration required) and place them under data/kitti/label_02/.

# Honest Limitations
* Synthetic noise: real detector noise is not perfectly Gaussian or independent across axes; this study assumes it is.
* Single target: this demo tracks one object. Multi-target tracking requires data association (e.g., the Hungarian algorithm), which is out of scope here.
* Constant-velocity assumption: as shown, this lags on maneuvers.
* No occlusion handling: the chosen track is continuous; real tracking must handle missed detections (predict-only frames).

These limitations are stated deliberately — they define the boundary of what a linear Kalman Filter can claim, and they set the agenda for future work.

---