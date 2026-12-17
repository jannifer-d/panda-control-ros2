#!/usr/bin/env python3

import argparse
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time

from pathlib import Path

import yaml
import rclpy
from rclpy.signals import SignalHandlerOptions

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from controller_manager_msgs.srv import (
    ListControllers,
    SwitchController,
)

from panda_custom_controllers.msg import ControllerDebug


CONTROLLER = "panda_effort_controller"

DEBUG_TOPIC = "/panda_effort_controller/debug"

TOPICS = [
    DEBUG_TOPIC,
    "/joint_states",
    "/clock",
]

RECORDER = "panda_experiment_recorder"


class ExperimentMonitor(Node):

    def __init__(self):

        super().__init__("panda_experiment_monitor")

        self.first_stamp = None
        self.last_stamp = None
        self.message_count = 0

        self.list_client = self.create_client(
            ListControllers,
            "/controller_manager/list_controllers",
        )

        self.switch_client = self.create_client(
            SwitchController,
            "/controller_manager/switch_controller",
        )

        qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.subscription = self.create_subscription(
            ControllerDebug,
            DEBUG_TOPIC,
            self.debug_callback,
            qos,
        )

    def debug_callback(self, msg):

        stamp = (
            msg.stamp.sec * 1_000_000_000
            + msg.stamp.nanosec
        )

        if self.first_stamp is None:
            self.first_stamp = stamp

        if (
            self.last_stamp is not None
            and stamp < self.last_stamp
        ):
            raise RuntimeError(
                "Simulation timestamp moved backwards"
            )

        self.last_stamp = stamp
        self.message_count += 1

    def elapsed_simulation_time(self):

        if self.first_stamp is None:
            return 0.0

        return (
            self.last_stamp - self.first_stamp
        ) / 1e9

    def call_service(self, client, request, timeout=15.0):

        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("ROS service unavailable")

        future = client.call_async(request)

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=timeout,
        )

        if not future.done():
            future.cancel()
            raise TimeoutError("ROS service timed out")

        return future.result()

    def controller_states(self):

        response = self.call_service(
            self.list_client,
            ListControllers.Request(),
            timeout=5.0,
        )

        return {
            controller.name: controller.state
            for controller in response.controller
        }

    def switch_controller(self, activate):

        request = SwitchController.Request()

        request.activate_controllers = (
            [CONTROLLER] if activate else []
        )

        request.deactivate_controllers = (
            [] if activate else [CONTROLLER]
        )

        request.strictness = (
            SwitchController.Request.STRICT
        )

        request.activate_asap = True
        request.timeout.sec = 10

        response = self.call_service(
            self.switch_client,
            request,
            timeout=20.0,
        )

        if not response.ok:
            raise RuntimeError(
                "Controller switch failed"
            )


def start_process(command, log_path):

    print("Starting:", " ".join(map(str, command)))

    with log_path.open("w") as log:

        process = subprocess.Popen(
            list(map(str, command)),
            stdout=log,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            start_new_session=True,
        )

    return process


def stop_process(process, name):

    if process is None:
        return

    if process.poll() is not None:
        return

    print(f"Stopping {name}...")

    for sig, timeout in [
        (signal.SIGINT, 30),
        (signal.SIGTERM, 10),
        (signal.SIGKILL, 5),
    ]:

        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return

        try:
            process.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            continue

    raise RuntimeError(
        f"Unable to stop {name}"
    )


def check_process(process, name):

    if process.poll() is not None:
        raise RuntimeError(
            f"{name} exited unexpectedly: "
            f"{process.returncode}"
        )


def wait_for_controllers(monitor, launch_process):

    started = time.monotonic()
    deadline = started + 240.0

    while time.monotonic() < deadline:

        check_process(launch_process, "Gazebo launch")

        try:
            states = monitor.controller_states()

        except (RuntimeError, TimeoutError) as exc:

            elapsed = time.monotonic() - started

            print(
                f"Startup: {elapsed:.1f} s - "
                f"Waiting for controller manager: {exc}",
                flush=True,
            )

            time.sleep(0.5)
            continue

        elapsed = time.monotonic() - started

        print(
            f"Startup: {elapsed:.1f} s - "
            f"Controller states: {states}",
            flush=True,
        )

        if (
            states.get("joint_state_broadcaster") == "active"
            and states.get(CONTROLLER) == "inactive"
        ):
            print("Both controllers are ready")
            return

        time.sleep(1.0)

    raise TimeoutError("Controller startup timed out")


def wait_for_recorder(monitor, recorder_process, launch_process):

    deadline = time.monotonic() + 30.0

    while time.monotonic() < deadline:

        check_process(recorder_process, "Rosbag recorder")
        check_process(launch_process, "Gazebo launch")

        rclpy.spin_once(
            monitor,
            timeout_sec=0.2,
        )

        ready = all(
            any(
                endpoint.node_name == RECORDER
                for endpoint in
                monitor.get_subscriptions_info_by_topic(topic)
            )
            for topic in TOPICS
        )

        if ready:
            print("Recorder subscribed to all topics")
            return

    raise TimeoutError("Recorder discovery timed out")


def main():

    parser = argparse.ArgumentParser(
        description="Automated Panda simulation experiment"
    )

    parser.add_argument("--name", required=True)

    parser.add_argument(
        "--duration",
        type=float,
        required=True,
        help="Experiment duration in simulation seconds",
    )

    parser.add_argument(
        "--wall-timeout",
        type=float,
        default=180.0,
    )

    parser.add_argument(
        "--config",
        type=Path,
        default=None,
    )

    args = parser.parse_args()

    if not re.fullmatch(
        r"[A-Za-z0-9_-]+", args.name
    ):
        parser.error("Invalid experiment name")

    if (
        not math.isfinite(args.duration)
        or args.duration <= 0.0
    ):
        parser.error("Duration must be finite and positive")

    if (
        not math.isfinite(args.wall_timeout)
        or args.wall_timeout <= 0.0
    ):
        parser.error("Wall timeout must be finite and positive")

    scripts = Path(__file__).resolve().parent
    package = scripts.parent
    workspace = package.parent

    config = args.config or (
        package / "config" /
        "panda_effort_controllers.yaml"
    )

    config = config.resolve()

    configuration = yaml.safe_load(
        config.read_text()
    )

    params = configuration[
        CONTROLLER
    ]["ros__parameters"]

    manager_params = configuration[
        "controller_manager"
    ]["ros__parameters"]

    # Initial automation validation:
    # allow only the existing zero-torque controller.
    if params.get("zero_torque_mode") is not True:
        raise RuntimeError(
            "Initial runner supports zero-torque mode only"
        )

    if params.get("debug_enabled") is not True:
        raise RuntimeError("Debug telemetry must be enabled")

    if manager_params.get("enforce_command_limits") is not True:
        raise RuntimeError("Command limits must remain enabled")

    output = (
        workspace / "experiments" / args.name
    )

    output.mkdir(
        parents=True,
        exist_ok=False,
    )

    saved_config = output / "configuration.yaml"

    shutil.copy2(config, saved_config)

    bag = output / "bag"

    summary = {
        "name": args.name,
        "requested_duration_s": args.duration,
        "status": "started",
    }

    launch_process = None
    recorder_process = None
    monitor = None
    activation_attempted = False

    rclpy.init(
        signal_handler_options=SignalHandlerOptions.NO
    )

    try:

        monitor = ExperimentMonitor()

        # Refuse to run against an existing controller manager.
        if monitor.list_client.wait_for_service(
            timeout_sec=2.0
        ):
            raise RuntimeError(
                "Another controller manager is running"
            )

        launch_process = start_process(
            [
                "ros2", "launch",
                "panda_custom_controllers",
                "panda_effort_spawn.launch.py",
                f"controllers_file:={saved_config}",
            ],
            output / "launch.log",
        )

        wait_for_controllers(
            monitor,
            launch_process,
        )

        recorder_process = start_process(
            [
                "ros2", "bag", "record",
                "-o", str(bag),
                "-s", "mcap",
                "--node-name", RECORDER,
                "--disable-keyboard-controls",
                "--topics", *TOPICS,
            ],
            output / "recorder.log",
        )

        wait_for_recorder(
            monitor,
            recorder_process,
            launch_process,
        )

        print("Activating controller")

        activation_attempted = True

        monitor.switch_controller(activate=True)

        deadline = (
            time.monotonic() + args.wall_timeout
        )

        last_report = time.monotonic() - 1.0

        while (
            monitor.elapsed_simulation_time()
            < args.duration
        ):

            check_process(
                launch_process, "Gazebo launch"
            )

            check_process(
                recorder_process, "Rosbag recorder"
            )

            if time.monotonic() >= deadline:
                raise TimeoutError(
                    "Experiment wall-clock timeout"
                )

            rclpy.spin_once(
                monitor,
                timeout_sec=0.1,
            )

            elapsed = (
                monitor.elapsed_simulation_time()
            )

            if time.monotonic() - last_report >= 1.0:

                print(
                    f"Simulation time: "
                    f"{elapsed:.3f} / "
                    f"{args.duration:.3f} s",
                    flush=True,
                )

                last_report = time.monotonic()

        monitor.switch_controller(activate=False)

        activation_attempted = False

        states = monitor.controller_states()

        if states.get(CONTROLLER) != "inactive":
            raise RuntimeError(
                "Controller did not become inactive"
            )

        summary["observed_duration_s"] = (
            monitor.elapsed_simulation_time()
        )

        summary["monitor_debug_messages"] = (
            monitor.message_count
        )

        summary["status"] = "recorded"

    except (Exception, KeyboardInterrupt) as exc:

        summary["status"] = "failed"
        summary["error"] = str(exc) or type(exc).__name__

        print(
            "Experiment failed:",
            summary["error"],
            file=sys.stderr,
        )

    finally:

        if activation_attempted and monitor is not None:

            try:
                monitor.switch_controller(activate=False)
            except Exception as exc:
                summary["deactivation_error"] = str(exc)

        for process, name in [
            (recorder_process, "rosbag recorder"),
            (launch_process, "Gazebo launch"),
        ]:

            try:
                stop_process(process, name)
            except Exception as exc:
                summary["status"] = "failed"
                summary[f"{name}_cleanup_error"] = str(exc)

        if monitor is not None:
            monitor.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

        (output / "experiment_summary.json").write_text(
            json.dumps(summary, indent=2)
        )

    if summary["status"] != "recorded":
        return 1

    if not (bag / "metadata.yaml").is_file():

        summary["status"] = "failed"
        summary["error"] = "Bag metadata missing"

    else:

        try:

            subprocess.run(
                [
                    sys.executable,
                    str(scripts / "extract_controller_debug.py"),
                    str(bag),
                    str(output / "controller_debug.csv"),
                ],
                check=True,
                timeout=120,
            )

            subprocess.run(
                [
                    sys.executable,
                    str(scripts / "plot_controller_debug.py"),
                    str(output / "controller_debug.csv"),
                    str(output / "plots"),
                ],
                check=True,
                timeout=120,
            )

            summary["status"] = "completed"

        except Exception as exc:

            summary["status"] = "failed"
            summary["error"] = str(exc)

    (output / "experiment_summary.json").write_text(
        json.dumps(summary, indent=2)
    )

    print(json.dumps(summary, indent=2))

    print("Results directory:", output)

    return 0 if summary["status"] == "completed" else 1


if __name__ == "__main__":
    sys.exit(main())
