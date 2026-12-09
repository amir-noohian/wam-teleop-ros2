"""Run a trained DMP on the ROS 2 follower."""

import argparse
from contextlib import suppress
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from wam_teleop.msg import PolicyState, PolicyTarget

from .dmp import DMP, Rollout


STATE_TIMEOUT_NS = 100_000_000


class PolicyRunner:
    def __init__(self, node, model, rate, speed):
        self.node = node
        self.model = model
        self.duration = model.duration / speed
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
        if state is None or not 0 <= time.monotonic_ns() - state.sample_time_ns < STATE_TIMEOUT_NS:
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
            if dt_ns >= STATE_TIMEOUT_NS:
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
    parser.add_argument("--rate", type=float, default=100, help="policy update rate in Hz")
    parser.add_argument("--speed", type=float, default=0.25, help="speed relative to the demonstration")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not 20 <= args.rate <= 500 or not 0 < args.speed <= 1:
        parser.error("expected a rate of 20–500 Hz and speed in (0, 1]")
    try:
        model = DMP.load(args.model)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(1, f"Could not load the DMP model: {error}\n")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("dmp_policy", namespace="/wam")
    try:
        runner = PolicyRunner(node, model, args.rate, args.speed)
        runner.node.get_logger().info("Waiting for follower policy state. Use 'g', then 'p' on the follower.")
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
