#!/usr/bin/env python3

import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import rosbag2_py

from rclpy.serialization import deserialize_message
from panda_custom_controllers.msg import ControllerDebug


def main():

    parser = argparse.ArgumentParser(
        description="Extract Panda controller debug telemetry"
    )

    parser.add_argument("bag")
    parser.add_argument("output")

    args = parser.parse_args()

    reader = rosbag2_py.SequentialReader()

    reader.open(
        rosbag2_py.StorageOptions(
            uri=args.bag,
            storage_id="mcap"
        ),
        rosbag2_py.ConverterOptions("", "")
    )

    topic_name = "/panda_effort_controller/debug"

    rows = []
    first_stamp = None

    while reader.has_next():

        topic, data, bag_timestamp = reader.read_next()

        if topic != topic_name:
            continue

        msg = deserialize_message(data, ControllerDebug)

        stamp_ns = (
            msg.stamp.sec * 1000000000
            + msg.stamp.nanosec
        )

        if first_stamp is None:
            first_stamp = stamp_ns

        row = {
            "time": (stamp_ns - first_stamp) / 1e9,
            "stamp_ns": stamp_ns,
            "bag_timestamp_ns": bag_timestamp,
            "update_index": msg.update_index,
            "dt": msg.dt,
            "zero_torque_mode": msg.zero_torque_mode
        }

        for i in range(7):

            j = i + 1

            row[f"q{j}"] = msg.q[i]
            row[f"dq{j}"] = msg.dq[i]

            row[f"q_ref{j}"] = msg.q_ref[i]
            row[f"dq_ref{j}"] = msg.dq_ref[i]

            row[f"error{j}"] = msg.position_error[i]
            row[f"tau_cmd{j}"] = msg.tau_cmd[i]

        rows.append(row)

    if not rows:
        raise RuntimeError("No controller debug messages found")

    df = pd.DataFrame(rows)

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)

    df.to_csv(output, index=False)

    print("\n===== EXTRACTION COMPLETE =====")
    print("Messages:", len(df))
    print("Columns:", len(df.columns))
    print("Simulation duration:", df["time"].iloc[-1], "s")
    print("Missing values:", df.isna().sum().sum())
    print("Output:", output)


if __name__ == "__main__":
    main()
