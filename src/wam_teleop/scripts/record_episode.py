#!/usr/bin/env python3
"""Record a ROS 2 WAM demonstration without sending commands to either arm."""

import argparse
from contextlib import ExitStack, suppress
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time
from uuid import uuid4

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from wam_teleop.msg import ArmState

from record_joystick import RecordJoystick


ARM_FILES = {"leader": "leader.csv", "follower": "state.csv"}
VECTORS = {
    "jp": ("joint_position", 7),
    "jv": ("joint_velocity", 7),
    "dyn": ("dynamics_torque", 7),
    "ext": ("external_torque", 7),
    "ext_filt": ("filtered_external_torque", 7),
    "tool_position": ("tool_position", 3),
    "tool_quaternion": ("tool_orientation_wxyz", 4),
}
STATE_FIELDS = (
    "sample_time_ns", "echoed_sample_time_ns", "linked",
    "gripper_command", "gripper_feedback_valid", "gripper_position",
    "gripper_velocity", "gripper_torque", "gripper_current_a",
    "gripper_object_status", "gripper_fault",
)


class Episode:
    def __init__(self, args, started_ns):
        self.started_ns = started_ns
        started_utc = datetime.now(timezone.utc)
        name = started_utc.strftime("episode_%Y%m%dT%H%M%S_") + uuid4().hex[:8]
        self.path = args.output / (name + ".partial")
        self.saved_path = args.output / name
        self.path.mkdir(parents=True)
        self.metadata = {
            "task": args.task, "started_utc": started_utc.isoformat(),
            "camera_topic": args.camera_topic,
            "samples": {arm: 0 for arm in ARM_FILES},
            "frames": 0,
        }
        self.first_stamp = {}
        self.last_stamp = {}
        self.state_writers = {}
        self.frame_writer = None
        with ExitStack() as files:
            for arm, filename in ARM_FILES.items():
                stream = files.enter_context((self.path / filename).open("w", newline=""))
                writer = csv.writer(stream)
                writer.writerow((
                    "t_ns", "receive_t_ns", *STATE_FIELDS,
                    *(f"{arm}_{field}_{i}" for field, (_, size) in VECTORS.items()
                      for i in range(1, size + 1)),
                ))
                self.state_writers[arm] = writer
            if args.camera_topic:
                (self.path / "images").mkdir()
                stream = files.enter_context((self.path / "frames.csv").open("w", newline=""))
                self.frame_writer = csv.writer(stream)
                self.frame_writer.writerow(("receive_t_ns", "image", "ros_stamp_ns"))
            self.files = files.pop_all()

    def state(self, arm, message, received_ns):
        stamp = message.sample_time_ns
        if stamp <= self.last_stamp.get(arm, 0):
            return
        first = self.first_stamp.setdefault(arm, stamp)
        self.state_writers[arm].writerow((
            stamp - first, received_ns - self.started_ns,
            *(getattr(message, field) for field in STATE_FIELDS),
            *(value for field, _ in VECTORS.values() for value in getattr(message, field)),
        ))
        self.last_stamp[arm] = stamp
        self.metadata["samples"][arm] += 1

    def frame(self, message, received_ns):
        jpeg = bytes(message.data)
        if not jpeg.startswith(b"\xff\xd8"):
            return
        image = f"images/{self.metadata['frames']:06d}.jpg"
        (self.path / image).write_bytes(jpeg)
        stamp = message.header.stamp
        self.frame_writer.writerow((received_ns - self.started_ns, image, stamp.sec * 10**9 + stamp.nanosec))
        self.metadata["frames"] += 1

    def save(self):
        self.files.close()
        (self.path / "metadata.json").write_text(json.dumps(self.metadata, indent=2) + "\n")
        self.path.rename(self.saved_path)
        counts = self.metadata["samples"]
        print(f"Saved {self.saved_path} ({counts['follower']} follower samples, "
              f"{counts['leader']} leader samples, {self.metadata['frames']} frames)", flush=True)


class Recorder:
    def __init__(self, node, args):
        self.args = args
        self.episode = None
        self.done = False
        self.joystick = None
        if args.duration is None:
            self.joystick = RecordJoystick(args.joystick or "/dev/input/js0", args.record_button)
        qos = QoSProfile(depth=32, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        for arm in ARM_FILES:
            node.create_subscription(
                ArmState, f"{arm}/state", lambda message, arm=arm: self.state(arm, message), qos,
            )
        if args.camera_topic:
            from sensor_msgs.msg import CompressedImage

            node.create_subscription(CompressedImage, args.camera_topic, self.frame, qos_profile_sensor_data)
        node.create_timer(0.02, self.poll_controls, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def start(self, now):
        self.episode = Episode(self.args, now)
        print(f"Recording {self.episode.saved_path.name}", flush=True)

    def save(self):
        if self.episode:
            self.episode.save()
            self.episode = None

    def state(self, arm, message):
        received_ns = time.monotonic_ns()
        if not message.sample_time_ns or not all(map(math.isfinite, message.joint_position)):
            return
        if self.args.duration is not None and arm == "follower" and not self.episode and not self.done:
            self.start(received_ns)
        if self.episode:
            self.episode.state(arm, message, received_ns)

    def frame(self, message):
        if self.episode:
            self.episode.frame(message, time.monotonic_ns())

    def poll_controls(self):
        now = time.monotonic_ns()
        if self.joystick:
            if self.joystick.connect() is None:
                return
            for _ in range(self.joystick.read_presses()):
                if self.episode:
                    self.save()
                else:
                    self.start(now)
        elif self.episode and now - self.episode.started_ns >= self.args.duration * 1e9:
            self.done = True
            self.save()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", default="teleop", help="Task name to save in the episode metadata")
    parser.add_argument("--output", type=Path, default=Path("src/wam_teleop/episodes"), help="Episode parent directory")
    trigger = parser.add_mutually_exclusive_group()
    trigger.add_argument("--joystick", help="Recording joystick device (default /dev/input/js0)")
    trigger.add_argument("--duration", type=float, help="Record this many seconds after the first follower sample")
    parser.add_argument("--record-button", type=int, help="Linux joystick button index")
    parser.add_argument("--camera-topic", help="Optional JPEG sensor_msgs/msg/CompressedImage topic")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be finite and positive")
    if args.record_button is not None and (args.duration is not None or not 0 <= args.record_button <= 255):
        parser.error("--record-button must be 0–255 and requires joystick-triggered recording")

    rclpy.init()
    node = rclpy.create_node("record_episode", namespace="/wam")
    recorder = None
    try:
        recorder = Recorder(node, args)
        if args.duration is not None:
            print("Waiting for follower state.", flush=True)
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            while rclpy.ok() and not recorder.done:
                rclpy.spin_once(node)
        recorder.save()
    finally:
        if recorder:
            if recorder.episode:
                recorder.episode.files.close()
            if recorder.joystick:
                recorder.joystick.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
