#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage, Image
from cv_bridge import CvBridge
import cv2
import numpy as np

class Decompress(Node):
    def __init__(self):
        super().__init__('jackal_decompress')
        self.bridge = CvBridge()
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(Image, '/jackal_cam/image', 10)
        self.sub = self.create_subscription(
            CompressedImage,
            '/jackal1/sensors/camera_0/color/compressed',
            self.cb,
            qos,
        )
        self.n = 0

    def cb(self, msg: CompressedImage):
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if bgr is None:
            return
        out = self.bridge.cv2_to_imgmsg(bgr, encoding='bgr8')
        out.header = msg.header
        self.pub.publish(out)
        self.n += 1
        if self.n % 30 == 1:
            self.get_logger().info(f'frame {self.n} {bgr.shape}')

def main():
    rclpy.init()
    node = Decompress()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
