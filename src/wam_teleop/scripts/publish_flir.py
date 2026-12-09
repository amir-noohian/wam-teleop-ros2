#!/usr/bin/env python3
"""Publish the BGR frames from flir_capture as ROS 2 JPEG images."""

import argparse
import struct
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage


FRAME_HEADER = struct.Struct("<QII")
MAX_FRAME_BYTES = 128 * 1024 * 1024


def publish_stream(node, topic, stream):
    publisher = node.create_publisher(CompressedImage, topic, qos_profile_sensor_data)
    wall_offset_ns = time.time_ns() - time.monotonic_ns()
    sent = 0
    while rclpy.ok():
        header = stream.read(FRAME_HEADER.size)
        if not header:
            break
        if len(header) != FRAME_HEADER.size:
            raise ValueError("incomplete FLIR frame header")
        captured_ns, width, height = FRAME_HEADER.unpack(header)
        size = width * height * 3
        if not 0 < size <= MAX_FRAME_BYTES:
            raise ValueError(f"invalid FLIR frame dimensions {width} x {height}")
        data = stream.read(size)
        if len(data) != size:
            raise ValueError("incomplete FLIR frame")
        frame = np.frombuffer(data, dtype=np.uint8).reshape(height, width, 3)
        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise ValueError("JPEG encoding failed")

        message = CompressedImage(format="bgr8; jpeg compressed bgr8", data=jpeg.tobytes())
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(wall_offset_ns + captured_ns, 10**9)
        publisher.publish(message)
        sent += 1
        if sent == 1:
            node.get_logger().info(f"Publishing FLIR frames on {topic}")

    if sent == 0:
        raise ValueError("no frames received from flir_capture")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/camera/image_raw/compressed")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("flir_camera")
    try:
        publish_stream(node, args.topic, sys.stdin.buffer)
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError, cv2.error) as error:
        parser.exit(1, f"Could not publish the FLIR stream: {error}\n")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
