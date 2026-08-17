#!/usr/bin/env python3
"""Plot FAST-LIO mat_out.txt position columns as a 3D trajectory."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import tempfile

# Use a writable cache in restricted/containerized environments.
os.environ.setdefault(
    "MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / f"matplotlib-{os.getuid()}")
)

import matplotlib
import numpy as np

# Ubuntu's system ``mpl_toolkits`` can be imported during Python startup while
# matplotlib itself comes from pip.  Make the toolkit lookup prefer the copy
# shipped with the active matplotlib installation so their versions match.
import mpl_toolkits

_bundled_toolkits = str(Path(matplotlib.__file__).parent.parent / "mpl_toolkits")
if _bundled_toolkits not in mpl_toolkits.__path__:
    mpl_toolkits.__path__.insert(0, _bundled_toolkits)

from mpl_toolkits.mplot3d import Axes3D
import matplotlib.pyplot as plt


def set_axes_equal(ax) -> None:
    """Make 3D axes use the same scale so the trajectory shape is not skewed."""
    x_limits = ax.get_xlim3d()
    y_limits = ax.get_ylim3d()
    z_limits = ax.get_zlim3d()

    x_range = abs(x_limits[1] - x_limits[0])
    y_range = abs(y_limits[1] - y_limits[0])
    z_range = abs(z_limits[1] - z_limits[0])
    max_range = max(x_range, y_range, z_range)

    x_mid = sum(x_limits) / 2.0
    y_mid = sum(y_limits) / 2.0
    z_mid = sum(z_limits) / 2.0
    half = max_range / 2.0

    ax.set_xlim3d(x_mid - half, x_mid + half)
    ax.set_ylim3d(y_mid - half, y_mid + half)
    ax.set_zlim3d(z_mid - half, z_mid + half)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Plot 3D position trajectory from FAST-LIO Log/mat_out.txt."
    )
    parser.add_argument(
        "input",
        nargs="?",
        default="src/slam/FAST_LIO_ROS2/Log/mat_out.txt",
        help="Path to mat_out.txt.",
    )
    parser.add_argument(
        "--cols",
        type=int,
        nargs=3,
        default=(4, 5, 6),
        metavar=("X_COL", "Y_COL", "Z_COL"),
        help="Zero-based columns for x y z. Default: 4 5 6.",
    )
    parser.add_argument(
        "--output",
        "-o",
        default="mat_out_3d.png",
        help="Output image path. Default: mat_out_3d.png.",
    )
    parser.add_argument(
        "--show",
        action="store_true",
        help="Show an interactive window after saving the image.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    input_path = Path(args.input).expanduser()
    output_path = Path(args.output).expanduser()

    data = np.loadtxt(input_path)
    if data.ndim == 1:
        data = data.reshape(1, -1)

    max_col = max(args.cols)
    if data.shape[1] <= max_col:
        raise ValueError(
            f"{input_path} has {data.shape[1]} columns, but --cols needs column {max_col}."
        )

    x, y, z = (data[:, col] for col in args.cols)

    fig = plt.figure(figsize=(10, 8), dpi=140)
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(x, y, z, color="#2563eb", linewidth=1.4, label="trajectory")
    ax.scatter(x[0], y[0], z[0], color="#16a34a", s=45, label="start")
    ax.scatter(x[-1], y[-1], z[-1], color="#dc2626", s=45, label="end")

    ax.set_title("FAST-LIO 3D Position")
    ax.set_xlabel(f"X position / column {args.cols[0]}")
    ax.set_ylabel(f"Y position / column {args.cols[1]}")
    ax.set_zlabel(f"Z position / column {args.cols[2]}")
    ax.grid(True, linestyle="--", alpha=0.35)
    ax.legend()
    set_axes_equal(ax)
    fig.tight_layout()

    output_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_path)
    print(f"Saved 3D trajectory plot to {output_path}")

    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
