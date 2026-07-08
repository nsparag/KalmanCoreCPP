# Design Decisions

This document records the significant engineering decisions made in
KalmanCoreCPP. Each entry captures **what** was decided, **why** it was
decided, and **what alternatives** were rejected. The intent is to give
future maintainers enough context to change decisions deliberately
instead of by accident.

Format inspired by [Architecture Decision Records## 1. Language: Modern C++17

**Decision.** The library targets C++17.

**Context.** A choice was needed between C++14, C++17, and C++20.

**Alternatives.** C++14 (max toolchain compatibility) or C++20 (concepts, ranges).

**Rationale.** C++17 offers `[[nodiscard]]`, structured bindings, `std::optional`,
and `if constexpr`, all of which improve API clarity, while remaining available
in every current LTS Linux distribution, embedded toolchain, and CI runner.
C++20 features are attractive but not yet uniformly supported.

**Consequences.** Users must have a C++17-capable compiler (GCC 7+, Clang 5+,
MSVC 19.15+). This is essentially universal today.

---

## 2. Matrix Backend: Eigen

**Decision.** Use Eigen (via `find_package(Eigen3 REQUIRED)`) for all matrix
and vector operations.

**Context.** A linear Kalman Filter requires matrix multiplication, transpose,
solve, and decomposition. Implementing these in-house is a significant
undertaking with high numerical risk.

**Alternatives.** A custom matrix class; other libraries (Armadillo, Blaze, xtensor).

**Rationale.** Eigen is header-only, widely deployed in robotics and estimation,
provides expression templates that avoid unnecessary temporaries, and offers
numerically-tested decompositions such as `LDLT`. Implementing these
correctly ourselves would distract from the actual filter design.

**Consequences.** Eigen becomes a required dependency. Types are aliased in
`kalmancore/Types.hpp` so users write `kalmancore::Matrix` rather than
`Eigen::MatrixXd`, isolating Eigen behind a thin façade.

---

## 3. Scope: Linear KF Only for v0.1

**Decision.** Version 0.1 implements only the linear discrete-time Kalman Filter.
EKF, UKF, and sensor fusion are deferred to future modules.

**Context.** The library should demonstrate industry-grade engineering rather
than breadth of features.

**Alternatives.** Ship EKF and UKF stubs alongside the linear KF; ship a
combined `Filter` base class covering all variants.

**Rationale.** Shipping one implementation with excellent tests, documentation,
and examples is more valuable than shipping three half-finished ones.
Extending later is straightforward because the module structure already
anticipates it.

**Consequences.** The repo layout reserves top-level directories such as
`EKF/` for future modules without creating empty placeholders in the
current release.

---

## 4. API: Fully Constructed Objects

**Decision.** The `KalmanFilter` constructor takes all system matrices and
the initial state, validates them, and leaves the object ready for use.
There is no `init()` method and no `setA()`/`setH()` setters.

**Context.** A filter with mutable system matrices makes reasoning about
correctness harder and invites misuse.

**Alternatives.** Default-construct + `init()`; expose setters for every matrix.

**Rationale.** Matches the C++ Core Guidelines principle that an object
should be usable immediately after construction (RAII). Prevents "was the
filter initialised?" bugs entirely. Time-varying systems will be handled
by a dedicated API when needed, rather than by opening the current class
to mutation.

**Consequences.** Users who need to change matrices must construct a new
filter, or wait for the time-varying API.

---

## 5. Control Input Matrix Is Optional

**Decision.** `B` may be an empty `0×0` matrix, denoting "no control input".
`predict()` (no argument) works in this case; `predict(u)` throws if `B` is empty.

**Context.** Many tracking problems have no control input. Forcing users to
invent a dummy `B` was undesirable.

**Alternatives.** Require `B` always; use a separate constructor without `B`.

**Rationale.** A single constructor keeps the API surface small. The empty
matrix is a natural sentinel and is validated explicitly.

**Consequences.** The two `predict()` overloads exist to make the intent
unambiguous, and the error messages distinguish the two failure modes.

---

## 6. Covariance Update: Joseph Form

**Decision.** The update step uses the Joseph form:
`P = (I - K H) P (I - K H)^T + K R K^T`.

**Context.** Two mathematically equivalent formulations exist for the
covariance update.

**Alternatives.** The simple form `P = (I - K H) P`.

**Rationale.** The simple form is numerically unstable. Round-off can cause
`P` to lose symmetry or drift toward being indefinite over many iterations.
The Joseph form is more expensive but preserves symmetry and
positive-semi-definiteness under floating-point arithmetic. The tests in
Phase 6 explicitly verify this property.

**Consequences.** Slightly higher computational cost per update step in
exchange for numerical robustness. The choice is validated by the
`CovarianceRemainsSymmetricOverManyIterations` test.

---

## 7. Kalman Gain: LDLT Solve, Not `.inverse()`

**Decision.** The gain is computed via `S.ldlt().solve(...)` rather than
`S.inverse()`.

**Context.** The gain equation `K = P Hᵀ Sˉ¹` naïvely calls for a matrix inverse.

**Alternatives.** Explicit `S.inverse()`; LU or QR solve.

**Rationale.** Explicit inversion is slower and numerically weaker than
solving. Because `S = H P Hᵀ + R` is symmetric positive-definite by
construction, LDLT is the correct, stable, and efficient choice.

**Consequences.** Users comparing the implementation with textbook formulas
must understand this substitution. It is documented in the source comment
next to the computation.

---

## 8. Header–Source Separation

**Decision.** Public API lives in `include/kalmancore/*.hpp`. Implementation
lives in `src/*.cpp`. Header-only design was not adopted.

**Context.** Header-only libraries are easier to consume but harder to compile
and slower to build.

**Alternatives.** Fully header-only distribution.

**Rationale.** Explicit separation compiles faster, hides implementation
details cleanly, and gives users a stable ABI. The matrix backend is
already header-only via Eigen, so this trade-off applies only to the
KalmanFilter class itself.

**Consequences.** Consumers link against a small static library
(`kalmancore_kf`) instead of dropping headers into their project.

---

## 9. Modular Layout: `common/`, `KF/`, Future `EKF/`

**Decision.** Each filter variant lives in its own top-level module, with
`common/` providing shared type aliases and utilities.

**Context.** A single "everything" library becomes hard to reason about as
more filters are added.

**Alternatives.** Single library; separate library per file; nested
subfolders under one top-level module.

**Rationale.** Each module has its own `CMakeLists.txt`, `include/`, `src/`,
`examples/`, and `tests/`. This scales cleanly to EKF, UKF, and sensor
fusion later. Users can choose which modules to build via CMake options.

**Consequences.** Slightly more CMake ceremony up front, in exchange for
a repo that stays navigable as it grows.

---

## 10. Testing: GoogleTest via `FetchContent`

**Decision.** GoogleTest is pulled in at configure time via `FetchContent`
with a pinned tag (`v1.14.0`). It is not required to be installed
system-wide.

**Context.** Testing frameworks can be installed globally or vendored per
project.

**Alternatives.** System `libgtest-dev`; git submodule.

**Rationale.** `FetchContent` gives everyone who clones the repo the same
GoogleTest version, reproducibly, without asking them to install anything.
This is essential for CI and for cross-platform developers.

**Consequences.** First configure requires internet access. Subsequent
builds are offline-friendly.

---

## 11. Testing Philosophy: Unit Tests + Scenario Tests

**Decision.** Two layers of tests exist:
- **Unit tests** for the `KalmanFilter` class (`test_kalman_filter.cpp`).
- **Scenario tests** mirroring each example
  (`test_example_{1d,2d,3d}_scenario.cpp`).

**Context.** Unit tests catch equation-level bugs. Scenario tests catch
end-to-end regressions (bad tuning, wrong RNG behavior, drift in
convergence).

**Alternatives.** Unit tests only; example-binary black-box tests only.

**Rationale.** Each layer catches a different class of bug. A pass at both
layers signals both mathematical correctness and useful real-world behavior.

**Consequences.** Some scenario setup is duplicated between the examples
and the scenario tests. If drift becomes a maintenance burden, the setup
can be extracted into a shared `scenarios/` module.

---

## 12. Example Output: CSV to stdout

**Decision.** Example binaries write CSV to `stdout`. They do not write
files themselves.

**Context.** Examples must be easy to run, easy to compose with other tools,
and easy to test.

**Alternatives.** Write to a hardcoded file; add `--output` flag.

**Rationale.** Shell redirection (`./example_1d > trajectory.csv`) is the
Unix idiom and lets examples be piped directly into plotters. No
filesystem assumptions are baked in. Errors go to `stderr` naturally.

**Consequences.** Users on Windows without a POSIX shell may find
redirection less familiar; this is documented in the example headers.

---

## 13. Visualization: External Python Tools

**Decision.** Plotting is done by Python scripts in `tools/`, not linked
into the C++ build.

**Context.** C++ has no standard plotting library; every option adds heavy
dependencies.

**Alternatives.** matplotlibcpp; Qt Charts; ROOT; ASCII plots in C++.

**Rationale.** Data scientists and engineers already have Python +
matplotlib. Producing data in C++ and consuming it in Python is the
industry norm for numerical libraries.

**Consequences.** Users who want plots must install `matplotlib` and
`pandas`. This is documented in the tool scripts themselves.

---

## 14. Build Orchestration: Bash Scripts

**Decision.** The repo ships `scripts/build.sh`, `scripts/test.sh`, and
`scripts/run.sh`.

**Context.** Users should be able to build and run everything in one command.

**Alternatives.** Rely on raw `cmake` / `ctest` invocations; ship a
`Makefile` wrapper; ship a Python-based task runner.

**Rationale.** Bash is available on every Linux and macOS machine, is
scriptable in CI, and requires no dependencies. The scripts are thin
wrappers over CMake, so the underlying tooling remains fully accessible.

**Consequences.** Native Windows users need WSL, Git Bash, or MSYS2. This
is acceptable for a first release; a PowerShell equivalent can be added
later.

---

## 15. Reproducibility: Fixed RNG Seeds Everywhere

**Decision.** Every test and every example that uses randomness fixes an
explicit seed (`std::mt19937 rng(42);` or similar).

**Context.** Tests that use `std::random_device` are flaky; examples that
change every run are hard to debug.

**Alternatives.** Non-deterministic seeds; parameterised seeds only.

**Rationale.** Determinism is essential for CI, regression comparisons, and
apples-to-apples benchmarking. Multi-seed tests explicitly loop over
several fixed seeds to guard against lucky-seed effects.

**Consequences.** Users copying scenario code into production should
switch to non-deterministic seeding for actual deployment, and this is
documented in the tests.