#!/usr/bin/env python3

import argparse
from pathlib import Path

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt


JOINTS = range(1, 8)

POSITION_LIMITS = [
    (-2.9671, 2.9671),
    (-1.8326, 1.8326),
    (-2.9671, 2.9671),
    (-3.1416, 0.0873),
    (-2.9671, 2.9671),
    (-0.0873, 3.8223),
    (-2.9671, 2.9671)
]

VELOCITY_LIMITS = [
    2.3925, 2.3925, 2.3925, 2.3925,
    2.8710, 2.8710, 2.8710
]


def save_figure(fig, output_dir, filename):

    for extension in ["png", "pdf"]:

        path = output_dir / f"{filename}.{extension}"

        fig.savefig(
            path,
            dpi=200,
            bbox_inches="tight"
        )

        print("Saved:", path)

    plt.close(fig)


def plot_joint_quantity(
    df,
    prefix,
    ylabel,
    title,
    filename,
    output_dir,
    limits=None
):

    fig, axes = plt.subplots(
        4, 2,
        figsize=(14, 11),
        sharex=True
    )

    axes = axes.flatten()

    for i in JOINTS:

        ax = axes[i - 1]

        ax.plot(
            df["time"],
            df[f"{prefix}{i}"],
            linewidth=1.2,
            label=f"Joint {i}"
        )

        if limits is not None:

            lower, upper = limits[i - 1]

            ax.axhline(
                lower,
                color="red",
                linestyle="--",
                linewidth=0.8,
                label="URDF limits"
            )

            ax.axhline(
                upper,
                color="red",
                linestyle="--",
                linewidth=0.8
            )

        ax.set_title(f"Panda Joint {i}")
        ax.set_ylabel(ylabel)
        ax.set_xlabel("Simulation time (s)")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best", fontsize=8)

    axes[7].set_visible(False)

    fig.suptitle(title, fontsize=16)
    fig.tight_layout()

    save_figure(fig, output_dir, filename)


def plot_displacement(df, output_dir):

    fig, ax = plt.subplots(figsize=(12, 6))

    for i in JOINTS:

        displacement = (
            df[f"q{i}"] - df[f"q{i}"].iloc[0]
        )

        ax.plot(
            df["time"],
            displacement,
            linewidth=1.3,
            label=f"Joint {i}"
        )

    ax.set_title(
        "Joint Displacement - Zero Torque Experiment"
    )

    ax.set_xlabel("Simulation time (s)")
    ax.set_ylabel("Angular displacement (rad)")
    ax.grid(True, alpha=0.3)
    ax.legend(ncol=2)

    fig.tight_layout()

    save_figure(
        fig,
        output_dir,
        "04_joint_displacement"
    )


def plot_sampling_intervals(df, output_dir):

    time = df["time"].to_numpy()

    dt_ms = np.diff(time) * 1000.0

    fig, ax = plt.subplots(figsize=(12, 5))

    ax.plot(
        time[1:],
        dt_ms,
        linewidth=0.6
    )

    ax.axhline(
        1.0,
        color="red",
        linestyle="--",
        label="Nominal 1 ms interval"
    )

    ax.set_title("Recorded Joint State Sampling Intervals")
    ax.set_xlabel("Simulation time (s)")
    ax.set_ylabel("Sample interval (ms)")
    ax.grid(True, alpha=0.3)
    ax.legend()

    fig.tight_layout()

    save_figure(
        fig,
        output_dir,
        "05_sampling_intervals"
    )


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "csv_path",
        type=Path
    )

    parser.add_argument(
        "--output-dir",
        type=Path,
        required=True
    )

    args = parser.parse_args()

    df = pd.read_csv(args.csv_path)

    args.output_dir.mkdir(
        parents=True,
        exist_ok=True
    )

    print("Loaded samples:", len(df))

    plot_joint_quantity(
        df,
        "q",
        "Position (rad)",
        "Joint Positions - Zero Torque Experiment",
        "01_joint_positions",
        args.output_dir,
        POSITION_LIMITS
    )

    velocity_limits = [
        (-v, v) for v in VELOCITY_LIMITS
    ]

    plot_joint_quantity(
        df,
        "dq",
        "Velocity (rad/s)",
        "Joint Velocities - Zero Torque Experiment",
        "02_joint_velocities",
        args.output_dir,
        velocity_limits
    )

    plot_joint_quantity(
        df,
        "effort",
        "Reported effort (Nm)",
        "Reported Joint Efforts - Zero Torque Experiment",
        "03_joint_efforts",
        args.output_dir
    )

    plot_displacement(df, args.output_dir)

    plot_sampling_intervals(df, args.output_dir)

    print("\nAll experimental plots generated.")


if __name__ == "__main__":
    main()
