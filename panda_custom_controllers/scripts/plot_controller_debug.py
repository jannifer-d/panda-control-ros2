#!/usr/bin/env python3

import argparse
from pathlib import Path

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt


def save_figure(fig, output, name):

    fig.tight_layout()

    fig.savefig(
        output / f"{name}.png",
        dpi=200,
        bbox_inches="tight"
    )

    fig.savefig(
        output / f"{name}.pdf",
        bbox_inches="tight"
    )

    plt.close(fig)

    print("Saved:", name)


def plot_joints(
    df, output, name, actual_prefix,
    ylabel, title, reference_prefix=None
):

    fig, axes = plt.subplots(
        4, 2,
        figsize=(13, 11),
        sharex=True
    )

    axes = axes.flatten()

    for i in range(1, 8):

        ax = axes[i - 1]

        ax.plot(
            df["time"],
            df[f"{actual_prefix}{i}"],
            label="Actual" if reference_prefix else name,
            linewidth=1.2
        )

        if reference_prefix:

            ax.plot(
                df["time"],
                df[f"{reference_prefix}{i}"],
                "--",
                label="Reference",
                linewidth=1.2
            )

        ax.set_title(f"Joint {i}")
        ax.set_ylabel(ylabel)
        ax.set_xlabel("Simulation time [s]")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best")

    axes[7].axis("off")

    fig.suptitle(title, fontsize=15)

    save_figure(fig, output, name)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument("csv")
    parser.add_argument("output")

    args = parser.parse_args()

    df = pd.read_csv(args.csv)

    if len(df) < 2:
        raise RuntimeError("Insufficient telemetry data")

    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)

    plot_joints(
        df, output,
        "joint_position_tracking",
        "q",
        "Position [rad]",
        "Actual and Reference Joint Positions",
        "q_ref"
    )

    plot_joints(
        df, output,
        "joint_velocity_tracking",
        "dq",
        "Velocity [rad/s]",
        "Actual and Reference Joint Velocities",
        "dq_ref"
    )

    plot_joints(
        df, output,
        "joint_position_error",
        "error",
        "Error [rad]",
        "Joint Position Tracking Error"
    )

    plot_joints(
        df, output,
        "requested_joint_torque",
        "tau_cmd",
        "Requested torque [Nm]",
        "Requested Torque Before Joint-Limit Enforcement"
    )

    fig, ax = plt.subplots(figsize=(12, 5))

    ax.plot(
        df["time"],
        df["dt"] * 1000,
        linewidth=0.8
    )

    ax.axhline(
        1.0,
        linestyle="--",
        label="Nominal controller period: 1 ms"
    )

    ax.set_xlabel("Simulation time [s]")
    ax.set_ylabel("Controller period [ms]")
    ax.set_title("Sampled Controller Update Period")
    ax.grid(True, alpha=0.3)
    ax.legend()

    save_figure(
        fig, output,
        "controller_update_period"
    )

    intervals = np.diff(
        df["stamp_ns"].to_numpy(dtype=np.int64)
    ) / 1e6

    fig, ax = plt.subplots(figsize=(12, 5))

    ax.plot(
        df["time"].iloc[1:],
        intervals,
        linewidth=0.8
    )

    ax.axhline(
        10.0,
        linestyle="--",
        label="Nominal telemetry interval: 10 ms"
    )

    ax.set_xlabel("Simulation time [s]")
    ax.set_ylabel("Sampling interval [ms]")
    ax.set_title("Telemetry Sampling Intervals")
    ax.grid(True, alpha=0.3)
    ax.legend()

    save_figure(
        fig, output,
        "telemetry_sampling_interval"
    )

    print("\nAll telemetry plots generated.")
    print("Output directory:", output)


if __name__ == "__main__":
    main()
