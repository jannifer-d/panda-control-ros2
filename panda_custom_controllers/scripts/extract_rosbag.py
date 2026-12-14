#!/usr/bin/env python3

import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import rosbag2_py

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState


JOINT_NAMES = [
    f"panda_joint{i}" for i in range(1, 8)
]


def extract_rosbag(bag_path, output_path):

    reader = rosbag2_py.SequentialReader()

    storage_options = rosbag2_py.StorageOptions(
        uri=str(bag_path),
        storage_id="mcap"
    )

    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr"
    )

    reader.open(storage_options, converter_options)

    rows = []
    first_stamp_ns = None
    skipped_messages = 0

    while reader.has_next():

        topic, data, bag_timestamp = reader.read_next()

        if topic != "/joint_states":
            continue

        msg = deserialize_message(data, JointState)

        joint_index = {
            name: i for i, name in enumerate(msg.name)
        }

        if not all(
            name in joint_index for name in JOINT_NAMES
        ):
            skipped_messages += 1
            continue

        if (
            len(msg.position) != len(msg.name)
            or len(msg.velocity) != len(msg.name)
        ):
            skipped_messages += 1
            continue

        stamp_ns = (
            msg.header.stamp.sec * 1_000_000_000
            + msg.header.stamp.nanosec
        )

        if first_stamp_ns is None:
            first_stamp_ns = stamp_ns

        row = {
            "time": (stamp_ns - first_stamp_ns) * 1e-9
        }

        for i, name in enumerate(JOINT_NAMES, start=1):

            index = joint_index[name]

            row[f"q{i}"] = msg.position[index]
            row[f"dq{i}"] = msg.velocity[index]

            row[f"effort{i}"] = (
                msg.effort[index]
                if index < len(msg.effort)
                else np.nan
            )

        rows.append(row)

    if not rows:
        raise RuntimeError(
            "No valid joint state messages found."
        )

    columns = (
        ["time"]
        + [f"q{i}" for i in range(1, 8)]
        + [f"dq{i}" for i in range(1, 8)]
        + [f"effort{i}" for i in range(1, 8)]
    )

    df = pd.DataFrame(rows, columns=columns)

    output_path.parent.mkdir(
        parents=True, exist_ok=True
    )

    df.to_csv(output_path, index=False)

    dt = np.diff(df["time"].to_numpy())
    positive_dt = dt[dt > 0]

    print("\n===== EXTRACTION RESULTS =====")
    print("Valid joint state messages:", len(df))
    print("Skipped messages:", skipped_messages)
    print("CSV columns:", len(df.columns))

    print(
        "Simulation duration:",
        df["time"].max() - df["time"].min(),
        "seconds"
    )

    print("Duplicate timestamps:", np.sum(dt == 0))
    print("Backward timestamps:", np.sum(dt < 0))
    print("Missing values:", df.isna().sum().sum())

    if positive_dt.size > 0:

        print(
            "Mean positive sample interval:",
            np.mean(positive_dt) * 1000,
            "ms"
        )

        print(
            "Median positive sample interval:",
            np.median(positive_dt) * 1000,
            "ms"
        )

        print(
            "Estimated sample frequency:",
            1.0 / np.mean(positive_dt),
            "Hz"
        )

    print("\nCSV saved to:", output_path)


def main():

    parser = argparse.ArgumentParser(
        description="Extract Panda joint states from MCAP."
    )

    parser.add_argument(
        "bag_path",
        type=Path
    )

    parser.add_argument(
        "--output",
        type=Path,
        required=True
    )

    args = parser.parse_args()

    extract_rosbag(
        args.bag_path.expanduser(),
        args.output.expanduser()
    )


if __name__ == "__main__":
    main()
