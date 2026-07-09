#!/usr/bin/env bash
# ============================================================
# KalmanCoreCPP
# ------------------------------------------------------------
# File     : scripts/run.sh
# Purpose  : Run one of the example binaries.
#
# Usage:
#     ./scripts/run.sh <example> [--save CSV]
#
# Examples:
#     1d   Run the 1D constant-velocity tracker.
#     2d   Run the 2D constant-velocity tracker.
#     3d   Run the 3D constant-velocity tracker.
#     kitti  Run the KITTI real-data vehicle tracker.
#
# Options:
#     -h, --help       Show this help and exit.
#     --save PATH      Redirect CSV output to PATH.
#
# Notes:
#     If the build directory is missing, this script builds first.
# ============================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_DIR="${PROJECT_ROOT}/build"
EXAMPLES_DIR="${BUILD_DIR}/KF/examples"

# ------------------------------------------------------------
# Help
# ------------------------------------------------------------

usage()
{
    sed -n '3,20p' "$0" | sed 's/^# \{0,1\}//'
    exit 0
}

# ------------------------------------------------------------
# Parse arguments
# ------------------------------------------------------------

EXAMPLE=""
SAVE_PATH=""

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)  usage ;;
        --save)     SAVE_PATH="$2"; shift 2 ;;
        1d|2d|3d|kitti)   EXAMPLE="$1";   shift ;;
        *)
            echo "Unknown argument: $1" >&2
            echo "Run '$0 --help' for usage." >&2
            exit 2
            ;;
    esac
done

if [[ -z "${EXAMPLE}" ]]; then
    echo "Error: no example specified." >&2
    echo "Run '$0 --help' for usage." >&2
    exit 2
fi

if [[ "${EXAMPLE}" == "kitti" ]]; then
    BINARY="${EXAMPLES_DIR}/kitti/kitti_tracking"
else
    BINARY="${EXAMPLES_DIR}/example_${EXAMPLE}"
fi

# ------------------------------------------------------------
# Build if the binary does not exist
# ------------------------------------------------------------

if [[ ! -x "${BINARY}" ]]; then
    echo "==> ${BINARY} not found; building first"
    "${SCRIPT_DIR}/build.sh"
fi

# ------------------------------------------------------------
# Run
# ------------------------------------------------------------

if [[ -n "${SAVE_PATH}" ]]; then
    echo "==> Running example_${EXAMPLE}, saving CSV to ${SAVE_PATH}"
    "${BINARY}" > "${SAVE_PATH}"
    echo "==> Wrote $(wc -l < "${SAVE_PATH}") lines to ${SAVE_PATH}"
else
    echo "==> Running example_${EXAMPLE} (output to stdout)"
    "${BINARY}"
fi