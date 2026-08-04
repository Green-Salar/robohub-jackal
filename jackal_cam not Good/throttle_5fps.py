#!/usr/bin/env python3
"""Laptop-only: re-publish Jackal compressed camera at ~5 Hz."""

from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

IN_TOPIC = "/jackal1/sensors/camera_0/color/compressed"
OUT_TOPIC = "/jackal_cam/compressed_5fps"
PERIOD_S = 1.0 / 5.0


class Throttle5Fps(Node):
    def __init__(self) -> None:
        super().__init__("jackal_cam_throttle_5fps")
        qos_sub = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.pub = self.create_publisher(CompressedImage, OUT_TOPIC, 10)
        self.sub = self.create_subscription(
            CompressedImage, IN_TOPIC, self.cb, qos_sub
        )
        self._next_t = 0.0
        self._n = 0
        self.get_logger().info(f"{IN_TOPIC} -> {OUT_TOPIC} @ ~5 Hz")

    def cb(self, msg: CompressedImage) -> None:
        now = time.monotonic()
        if now < self._next_t:
            return
        self._next_t = now + PERIOD_S
        self.pub.publish(msg)
        self._n += 1
        if self._n % 25 == 1:
            self.get_logger().info(f"forwarded frame {self._n}")


def main() -> None:
    rclpy.init()
    node = Throttle5Fps()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
