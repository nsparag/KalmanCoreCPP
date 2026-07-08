#!/usr/bin/env python3
# ============================================================
# KalmanCoreCPP
# ------------------------------------------------------------
# File     : plot_trajectory.py
# Purpose  : Visualize CSV output from example_1d, example_2d,
#            and example_3d.
#
# The plotter auto-detects the tracking dimension from the CSV
# header columns and dispatches to the appropriate visualization.
#
# By default the plot is saved as a PNG next to the input CSV
# (e.g. trajectory_2d.csv -> trajectory_2d.png). Use --save PATH
# for a custom path, or --show for an interactive window.
#
# Usage:
#     # Auto-save PNG next to the CSV:
#     python3 tools/plot_trajectory.py trajectory_2d.csv
#
#     # Custom save path:
#     python3 tools/plot_trajectory.py trajectory_3d.csv --save out.png
#
#     # Interactive display (requires a graphical environment):
#     python3 tools/plot_trajectory.py trajectory_1d.csv --show
#
#     # Pipe directly (CSV via stdin, save to explicit path):
#     ./build/KF/examples/example_2d | \
#         python3 tools/plot_trajectory.py - --save 2d.png
# ============================================================

import argparse
import os
import sys
from pathlib import Path

# Force a non-interactive backend BEFORE importing pyplot so the
# script works on headless systems (WSL without WSLg, CI, servers).
import matplotlib
if not (os.environ.get("DISPLAY") or sys.platform == "darwin"):
    matplotlib.use("Agg")

import matplotlib.pyplot as plt  # noqa: E402
import pandas as pd              # noqa: E402

# 3D projection is enabled by importing this module.
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401, E402


# ============================================================
# CSV loading and dimension detection
# ============================================================

COLUMNS_1D = {"k", "true_pos", "meas_pos", "est_pos", "est_vel"}

COLUMNS_2D = {
    "k",
    "true_x", "true_y",
    "meas_x", "meas_y",
    "est_x",  "est_y",
    "est_vx", "est_vy",
}

COLUMNS_3D = {
    "k",
    "true_x",  "true_y",  "true_z",
    "meas_x",  "meas_y",  "meas_z",
    "est_x",   "est_y",   "est_z",
    "est_vx",  "est_vy",  "est_vz",
}


def load_csv(path: str) -> pd.DataFrame:
    """Load a CSV file. Accepts '-' to read from stdin."""
    source = sys.stdin if path == "-" else path
    return pd.read_csv(source)


def detect_dimension(df: pd.DataFrame) -> int:
    """Determine the tracking dimension from CSV column names."""
    cols = set(df.columns)
    if COLUMNS_3D.issubset(cols):
        return 3
    if COLUMNS_2D.issubset(cols):
        return 2
    if COLUMNS_1D.issubset(cols):
        return 1
    raise ValueError(
        f"Unrecognized CSV format. Columns found: {sorted(cols)}"
    )


# ============================================================
# 1D plotter
# ============================================================

def plot_1d(df: pd.DataFrame) -> plt.Figure:
    fig, (ax_pos, ax_vel) = plt.subplots(
        nrows=2, ncols=1, figsize=(10, 8), sharex=True
    )

    ax_pos.plot(df["k"], df["true_pos"],
                label="True position", linewidth=2)
    ax_pos.scatter(df["k"], df["meas_pos"],
                   label="Noisy measurement",
                   color="tab:red", s=20, alpha=0.6)
    ax_pos.plot(df["k"], df["est_pos"],
                label="Kalman estimate",
                color="tab:green", linewidth=2)
    ax_pos.set_ylabel("Position [m]")
    ax_pos.set_title("Kalman Filter: 1D Constant-Velocity Tracking")
    ax_pos.legend(loc="best")
    ax_pos.grid(True, linestyle="--", alpha=0.5)

    ax_vel.plot(df["k"], df["est_vel"],
                label="Estimated velocity",
                color="tab:purple", linewidth=2)
    ax_vel.set_xlabel("Time step k")
    ax_vel.set_ylabel("Velocity [m/s]")
    ax_vel.legend(loc="best")
    ax_vel.grid(True, linestyle="--", alpha=0.5)

    fig.tight_layout()
    return fig


# ============================================================
# 2D plotter
# ============================================================

def plot_2d(df: pd.DataFrame) -> plt.Figure:
    fig = plt.figure(figsize=(12, 8))

    ax_xy = fig.add_subplot(1, 2, 1)
    ax_xy.plot(df["true_x"], df["true_y"],
               label="True trajectory", linewidth=2)
    ax_xy.scatter(df["meas_x"], df["meas_y"],
                  label="Noisy measurements",
                  color="tab:red", s=15, alpha=0.5)
    ax_xy.plot(df["est_x"], df["est_y"],
               label="Kalman estimate",
               color="tab:green", linewidth=2)
    ax_xy.set_xlabel("x [m]")
    ax_xy.set_ylabel("y [m]")
    ax_xy.set_title("2D Tracking: (x, y) Plane")
    ax_xy.set_aspect("equal", adjustable="datalim")
    ax_xy.legend(loc="best")
    ax_xy.grid(True, linestyle="--", alpha=0.5)

    ax_vel = fig.add_subplot(1, 2, 2)
    ax_vel.plot(df["k"], df["est_vx"],
                label="Estimated vx",
                color="tab:blue", linewidth=2)
    ax_vel.plot(df["k"], df["est_vy"],
                label="Estimated vy",
                color="tab:orange", linewidth=2)
    ax_vel.set_xlabel("Time step k")
    ax_vel.set_ylabel("Velocity [m/s]")
    ax_vel.set_title("Velocity Convergence")
    ax_vel.legend(loc="best")
    ax_vel.grid(True, linestyle="--", alpha=0.5)

    fig.suptitle("Kalman Filter: 2D Constant-Velocity Tracking",
                 fontsize=14)
    fig.tight_layout()
    return fig


# ============================================================
# 3D plotter
# ============================================================

def plot_3d(df: pd.DataFrame) -> plt.Figure:
    fig = plt.figure(figsize=(14, 8))

    ax_xyz = fig.add_subplot(1, 2, 1, projection="3d")
    ax_xyz.plot(df["true_x"], df["true_y"], df["true_z"],
                label="True trajectory", linewidth=2)
    ax_xyz.scatter(df["meas_x"], df["meas_y"], df["meas_z"],
                   label="Noisy measurements",
                   color="tab:red", s=10, alpha=0.4)
    ax_xyz.plot(df["est_x"], df["est_y"], df["est_z"],
                label="Kalman estimate",
                color="tab:green", linewidth=2)
    ax_xyz.set_xlabel("x [m]")
    ax_xyz.set_ylabel("y [m]")
    ax_xyz.set_zlabel("z [m]")
    ax_xyz.set_title("3D Tracking: (x, y, z) Space")
    ax_xyz.legend(loc="best")

    ax_vel = fig.add_subplot(1, 2, 2)
    ax_vel.plot(df["k"], df["est_vx"],
                label="Estimated vx",
                color="tab:blue", linewidth=2)
    ax_vel.plot(df["k"], df["est_vy"],
                label="Estimated vy",
                color="tab:orange", linewidth=2)
    ax_vel.plot(df["k"], df["est_vz"],
                label="Estimated vz",
                color="tab:purple", linewidth=2)
    ax_vel.set_xlabel("Time step k")
    ax_vel.set_ylabel("Velocity [m/s]")
    ax_vel.set_title("Velocity Convergence")
    ax_vel.legend(loc="best")
    ax_vel.grid(True, linestyle="--", alpha=0.5)

    fig.suptitle("Kalman Filter: 3D Constant-Velocity Tracking",
                 fontsize=14)
    fig.tight_layout()
    return fig


# ============================================================
# Dispatch and output
# ============================================================

PLOTTERS = {
    1: plot_1d,
    2: plot_2d,
    3: plot_3d,
}


def default_output_path(csv_path: str, dim: int) -> str:
    """Derive a PNG path from the input CSV path."""
    if csv_path == "-":
        return f"trajectory_{dim}d.png"
    return str(Path(csv_path).with_suffix(".png"))


def plot_trajectory(df: pd.DataFrame,
                    csv_path: str,
                    save_path: str | None,
                    show: bool) -> None:
    dim = detect_dimension(df)
    print(f"Detected {dim}D tracking data ({len(df)} rows).",
          file=sys.stderr)

    fig = PLOTTERS[dim](df)

    if show and not save_path:
        plt.show()
        return

    output = save_path if save_path else default_output_path(csv_path, dim)
    fig.savefig(output, dpi=150, bbox_inches="tight")
    print(f"Saved plot to {output}", file=sys.stderr)

    if show:
        plt.show()


# ============================================================
# Entry point
# ============================================================

def main() -> int:
    parser = argparse.ArgumentParser(
        description="Plot Kalman Filter trajectory CSV output "
                    "(auto-detects 1D / 2D / 3D). Saves a PNG by "
                    "default."
    )
    parser.add_argument(
        "csv",
        help="Path to CSV file (use '-' for stdin).",
    )
    parser.add_argument(
        "--save",
        metavar="PATH",
        default=None,
        help="Explicit output PNG path. "
             "Defaults to <csv-basename>.png next to the input CSV.",
    )
    parser.add_argument(
        "--show",
        action="store_true",
        help="Also open an interactive window (requires a display).",
    )
    args = parser.parse_args()

    df = load_csv(args.csv)
    plot_trajectory(df,
                    csv_path=args.csv,
                    save_path=args.save,
                    show=args.show)
    return 0


if __name__ == "__main__":
    sys.exit(main())