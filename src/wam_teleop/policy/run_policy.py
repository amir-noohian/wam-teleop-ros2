"""Run a trained DMP on the ROS 2 follower."""

import argparse
from contextlib import suppress
import os
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
import yaml
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from wam_teleop.msg import PolicyState, PolicyTarget

from .dmp import DMP, Rollout


class PolicyRunner:
    def __init__(self, node, model, rate, speed, state_timeout_ns):
        self.node = node
        self.model = model
        self.duration = model.duration / speed
        self.state_timeout_ns = state_timeout_ns
        self.state = None
        self.session = 0
        self.seen_disarmed = False
        self.last_sent_ns = 0
        self.rollout = None
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.publisher = node.create_publisher(PolicyTarget, "follower/policy/target", qos)
        node.create_subscription(PolicyState, "follower/policy/state", self.receive, qos)
        node.create_timer(1.0 / rate, self.step, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive(self, state):
        if self.state is None or state.sample_time_ns >= self.state.sample_time_ns:
            self.state = state

    def publish(self, state, position):
        self.publisher.publish(PolicyTarget(
            session=state.session, state_time_ns=state.sample_time_ns, joint_position=position.tolist(),
        ))
        self.last_sent_ns = state.sample_time_ns

    def step(self):
        state = self.state
        if state is None or not 0 <= time.monotonic_ns() - state.sample_time_ns < self.state_timeout_ns:
            if self.rollout is not None:
                self.node.get_logger().warn("Follower state timed out. Arm a new run to continue.")
                self.rollout = None
            return
        if state.sample_time_ns <= self.last_sent_ns:
            return

        if state.session != self.session:
            self.session = state.session
            self.rollout = None
            if state.session:
                if not self.seen_disarmed:
                    self.node.get_logger().warn("Follower was already armed. Press 's' and then re-arm.")
                    return
                self.seen_disarmed = False
                joints = np.asarray(state.joint_position)
                if not np.isfinite(joints).all():
                    self.node.get_logger().warn("No finite joint positions at rollout start. Arm a new run to continue.")
                    return
                # The follower validates start position and speed before creating a session.
                self.rollout = Rollout(self.model, joints, np.zeros_like(joints), self.duration)
                self.publish(state, joints)
                self.node.get_logger().info("DMP rollout started.")
                return
            self.node.get_logger().info("Follower disarmed.")

        if state.session == 0:
            self.seen_disarmed = True
            self.publish(state, self.model.start)
        elif self.rollout is not None:
            dt_ns = state.sample_time_ns - self.last_sent_ns
            if dt_ns >= self.state_timeout_ns:
                self.node.get_logger().warn("Follower state gap. Arm a new run to continue.")
                self.rollout = None
                return
            was_finished = self.rollout.finished
            self.publish(state, self.rollout.step(dt_ns * 1e-9))
            if self.rollout.finished and not was_finished:
                self.node.get_logger().info("DMP complete. Holding the final target until disarmed.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    config_dir = Path(os.environ.get("TELEOP_CONFIG_DIR") or Path(__file__).resolve().parents[1] / "config")
    parser.add_argument("--config", type=Path, default=config_dir / "teleop_config.yaml", help="policy YAML file")
    parser.add_argument("--rate", type=float, help="override the configured policy update rate in Hz")
    parser.add_argument("--speed", type=float, help="override the configured speed relative to the demonstration")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    try:
        config = yaml.safe_load(args.config.read_text())
        policy = config.get("policy", {}) if isinstance(config, dict) else None
        if not isinstance(policy, dict):
            raise ValueError("expected a policy mapping")
        rate = args.rate if args.rate is not None else float(policy.get("rate_hz", 100))
        speed = args.speed if args.speed is not None else float(policy.get("speed_scale", 0.25))
        state_timeout_ns = round(float(policy.get("state_timeout_ms", 100)) * 1_000_000)
        if not 20 <= rate <= 500 or not 0 < speed <= 1 or state_timeout_ns <= 0:
            raise ValueError("expected a rate of 20–500 Hz, speed in (0, 1], and a positive state timeout")
    except (OSError, ValueError, TypeError, OverflowError, yaml.YAMLError) as error:
        parser.exit(1, f"Invalid policy configuration in {args.config}: {error}\n")
    try:
        model = DMP.load(args.model)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(1, f"Could not load the DMP model: {error}\n")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("dmp_policy", namespace="/wam")
    try:
        runner = PolicyRunner(node, model, rate, speed, state_timeout_ns)
        runner.node.get_logger().info("Waiting for follower policy state. Use 'g', then 'p' on the follower.")
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
