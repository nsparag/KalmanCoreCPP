#!/usr/bin/env bash
# ============================================================
# KalmanCoreCPP
# ------------------------------------------------------------
# File     : scripts/build.sh
# Purpose  : Configure and build the project.
#
# Usage:
#     ./scripts/build.sh [options]
#
# Options:
#     -h, --help       Show this help and exit.
#     -c, --clean      Delete the build folder before configuring.
#     -r, --release    Build in Release mode (default: Debug).
#     -j N             Parallel build with N jobs (default: nproc).
#     --no-tests       Disable test target.
#     --no-examples    Disable example target.
# ============================================================

set -euo pipefail

# ------------------------------------------------------------
# Locate project root (this script may be called from anywhere).
# ------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_DIR="${PROJECT_ROOT}/build"

# ------------------------------------------------------------
# Defaults
# ------------------------------------------------------------

BUILD_TYPE="Debug"
CLEAN=0
JOBS="$(nproc 2>/dev/null || echo 4)"
BUILD_TESTS="ON"
BUILD_EXAMPLES="ON"

# ------------------------------------------------------------
# Help
# ------------------------------------------------------------

usage()
{
    sed -n '3,17p' "$0" | sed 's/^# \{0,1\}//'
    exit 0
}

# ------------------------------------------------------------
# Parse arguments
# ------------------------------------------------------------

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)         usage ;;
        -c|--clean)        CLEAN=1;                 shift ;;
        -r|--release)      BUILD_TYPE="Release";    shift ;;
        -j)                JOBS="$2";               shift 2 ;;
        --no-tests)        BUILD_TESTS="OFF";       shift ;;
        --no-examples)     BUILD_EXAMPLES="OFF";    shift ;;
        *)
            echo "Unknown option: $1" >&2
            echo "Run '$0 --help' for usage." >&2
            exit 2
            ;;
    esac
done

# ------------------------------------------------------------
# Optional clean
# ------------------------------------------------------------

if [[ "${CLEAN}" -eq 1 ]]; then
    echo "==> Cleaning build directory: ${BUILD_DIR}"
    rm -rf "${BUILD_DIR}"
fi

# ------------------------------------------------------------
# Configure
# ------------------------------------------------------------

echo "==> Configuring (${BUILD_TYPE}, tests=${BUILD_TESTS}, examples=${BUILD_EXAMPLES})"
cmake -S "${PROJECT_ROOT}" -B "${BUILD_DIR}" \
      -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
      -DBUILD_TESTS="${BUILD_TESTS}" \
      -DBUILD_EXAMPLES="${BUILD_EXAMPLES}"

# ------------------------------------------------------------
# Build
# ------------------------------------------------------------

echo "==> Building with ${JOBS} parallel jobs"
cmake --build "${BUILD_DIR}" --parallel "${JOBS}"

echo "==> Build complete: ${BUILD_DIR}"