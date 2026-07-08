#!/usr/bin/env bash
# ============================================================
# KalmanCoreCPP
# ------------------------------------------------------------
# File     : scripts/test.sh
# Purpose  : Build (if needed) and run the full test suite.
#
# Usage:
#     ./scripts/test.sh [options]
#
# Options:
#     -h, --help          Show this help and exit.
#     -c, --clean         Clean build before testing.
#     -r, --release       Test in Release mode (default: Debug).
#     -V, --verbose       Show ctest output for all tests.
#     -R, --filter REGEX  Run only tests matching the regex.
# ============================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_DIR="${PROJECT_ROOT}/build"

# ------------------------------------------------------------
# Defaults
# ------------------------------------------------------------

BUILD_ARGS=()
CTEST_ARGS=("--output-on-failure")

# ------------------------------------------------------------
# Help
# ------------------------------------------------------------

usage()
{
    sed -n '3,15p' "$0" | sed 's/^# \{0,1\}//'
    exit 0
}

# ------------------------------------------------------------
# Parse arguments
# ------------------------------------------------------------

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)          usage ;;
        -c|--clean)         BUILD_ARGS+=("--clean");         shift ;;
        -r|--release)       BUILD_ARGS+=("--release");       shift ;;
        -V|--verbose)       CTEST_ARGS+=("-V");              shift ;;
        -R|--filter)        CTEST_ARGS+=("-R" "$2");         shift 2 ;;
        *)
            echo "Unknown option: $1" >&2
            echo "Run '$0 --help' for usage." >&2
            exit 2
            ;;
    esac
done

# ------------------------------------------------------------
# Build first (delegates to build.sh)
# ------------------------------------------------------------

echo "==> Building before running tests"
"${SCRIPT_DIR}/build.sh" "${BUILD_ARGS[@]}"

# ------------------------------------------------------------
# Run tests
# ------------------------------------------------------------

echo "==> Running tests"
ctest --test-dir "${BUILD_DIR}" "${CTEST_ARGS[@]}"

echo "==> All tests passed"