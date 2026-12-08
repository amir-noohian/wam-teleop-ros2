#!/usr/bin/env python3

import argparse
import math
import statistics
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from wam_teleop.msg import ArmState


def collect_latency(message, samples):
    if message.round_trip_sample_time_ns and message.round_trip_ns:
        samples.setdefault(message.round_trip_sample_time_ns, message.round_trip_ns)


def main():
    parser = argparse.ArgumentParser(description="Measure ROS 2 WAM teleop round-trip latency.")
    parser.add_argument("--duration", type=float, default=5.0, help="Measurement window in seconds")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("--duration must be finite and positive")

    rclpy.init()
    node = rclpy.create_node("measure_latency", namespace="/wam")
    measurements = {"leader": {}, "follower": {}}
    try:
        for arm, samples in measurements.items():
            node.create_subscription(
                ArmState, f"{arm}/state",
                lambda message, samples=samples: collect_latency(message, samples),
                qos_profile_sensor_data,
            )
        deadline = time.monotonic() + args.duration
        while rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            rclpy.spin_once(node, timeout_sec=remaining)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    for arm, samples in measurements.items():
        if not samples:
            print(f"{arm}: no round-trip samples")
            continue
        values = sorted(ns / 1e6 for ns in samples.values())
        p95 = values[math.ceil(0.95 * len(values)) - 1]
        print(
            f"{arm}: {len(values)} samples, "
            f"min {values[0]:.3f} ms, median {statistics.median(values):.3f} ms, "
            f"p95 {p95:.3f} ms, max {values[-1]:.3f} ms"
        )
    return int(not all(measurements.values()))


if __name__ == "__main__":
    sys.exit(main())
