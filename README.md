# KalmanCoreCPP

**A modern C++17 library implementing a linear discrete-time Kalman Filter.**

Designed as a portfolio-grade reference implementation, `KalmanCoreCPP`
demonstrates industry practices for reusable numerical C++ libraries:
a clean class API, numerically stable equations, comprehensive tests,
worked examples, and professional build/documentation tooling.

---

## Highlights

- **Modern C++17** with clean, RAII-safe design
- **Numerically stable** covariance update using the Joseph form
- **Efficient gain computation** via `LDLT` decomposition (no explicit matrix inverse)
- **Full dimension validation** with descriptive exception messages
- **51 automated tests** covering equations, invariants, and end-to-end convergence
- **Three worked examples** — 1D, 2D, and 3D constant-velocity tracking
- **Auto-detecting Python plotter** producing publication-quality visualizations
- **CMake build system** with pinned GoogleTest via `FetchContent`
- **API documentation** at `docs/kf_api.md`
- **Doxygen API documentation** with LaTeX-rendered equations
- **Convenience scripts** for one-command build, test, and run

---

## Quick Start

```bash
git clone https://github.com/<your-github-username>/KalmanCoreCPP.git
cd KalmanCoreCPP

# Build the library, examples, and tests
./scripts/build.sh

# Run the full test suite (51 tests)
./scripts/test.sh

# Run a tracking example and view the plot
./scripts/run.sh 2d --save trajectory_2d.csv
python3 tools/plot_trajectory.py trajectory_2d.csv